// Copyright 2022 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <ros_gz_bridge/ros_gz_bridge.hpp>

#include <algorithm>
#include <cstddef>
#include <exception>
#include <memory>
#include <regex>
#include <set>
#include <string>
#include <vector>
#include <unordered_map>
#include <utility>

#include <gz/transport/TopicUtils.hh>

#include "bridge_handle_ros_to_gz.hpp"
#include "bridge_handle_gz_to_ros.hpp"
#include "get_mappings.hpp"

#include <rclcpp/expand_topic_or_service_name.hpp>

namespace ros_gz_bridge
{
namespace
{
/// \brief Default period, in milliseconds, of the lazy bridges' subscription checks
constexpr int kDefaultSubscriptionHeartbeatMs = 1000;
}  // namespace

RosGzBridge::RosGzBridge(const rclcpp::NodeOptions & options)
: rclcpp::Node("ros_gz_bridge", options)
{
  gz_node_ = std::make_shared<gz::transport::Node>();

  this->declare_parameter<int>("subscription_heartbeat", kDefaultSubscriptionHeartbeatMs);
  this->declare_parameter<std::string>("config_file", "");
  this->declare_parameter<bool>("lazy", kDefaultLazy);
  this->declare_parameter<bool>("expand_gz_topic_names", false);
  this->declare_parameter<bool>("override_timestamps_with_wall_time", false);
  this->declare_parameter<std::string>("override_frame_id", "");
  this->declare_parameter("bridge_names", std::vector<std::string>());
  this->declare_parameter("automated_bridge.enable", false);
  this->declare_parameter("automated_bridge.exclude_patterns", std::vector<std::string>());
  this->declare_parameter("automated_bridge.include_patterns", std::vector<std::string>());
  const auto names = this->get_parameter("bridge_names").as_string_array();
  const auto exclude_patterns =
    this->get_parameter("automated_bridge.exclude_patterns").as_string_array();
  const auto include_patterns =
    this->get_parameter("automated_bridge.include_patterns").as_string_array();

  this->set_automated_bridge_exclude_patterns(exclude_patterns);
  this->set_automated_bridge_include_patterns(include_patterns);

  using rclcpp::PARAMETER_STRING;
  using rclcpp::PARAMETER_NOT_SET;

  for (const auto & name : names) {
    const auto prefix = "bridges." + name + ".";

    const auto ros_type_name = this->declare_parameter(prefix + "ros_type_name", PARAMETER_STRING);
    if (ros_type_name.get_type() == PARAMETER_NOT_SET) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Bridge %s does not set required parameter ros_type_name.", name.c_str());
      continue;
    }

    const auto ros_topic_name = this->declare_parameter(prefix + "ros_topic_name", "");
    const auto service_name = this->declare_parameter(prefix + "service_name", "");
    const auto is_topic = !ros_topic_name.empty();
    const auto is_service = !service_name.empty();

    if (is_topic == is_service) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Bridge %s needs to set exactly one of ros_topic_name or service_name.", name.c_str());
      continue;
    }

    if (is_topic) {
      const auto gz_topic_name = this->declare_parameter(prefix + "gz_topic_name",
        PARAMETER_STRING);
      if (gz_topic_name.get_type() == PARAMETER_NOT_SET) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Bridge %s does not set required parameter gz_topic_name.", name.c_str());
        continue;
      }
      const auto gz_type_name = this->declare_parameter(prefix + "gz_type_name", PARAMETER_STRING);
      if (gz_type_name.get_type() == PARAMETER_NOT_SET) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Bridge %s does not set required parameter gz_type_name.", name.c_str());
        continue;
      }
      this->declare_parameter(prefix + "direction", "BIDIRECTIONAL");
      // Queue sizes default to 10 if qos_profile is not set.
      // If it is defined, they are applied only if they are non-negative.
      this->declare_parameter(prefix + "publisher_queue", -1);
      this->declare_parameter(prefix + "subscriber_queue", -1);
      this->declare_parameter(prefix + "lazy", this->get_parameter("lazy").as_bool());
      this->declare_parameter(prefix + "qos_profile", "");
      this->declare_parameter(prefix + "frame_id", "");
    } else {
      const auto gz_req_type = this->declare_parameter(prefix + "gz_req_type_name",
        PARAMETER_STRING);
      if (gz_req_type.get_type() == PARAMETER_NOT_SET) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Bridge %s does not set required parameter gz_req_type_name.", name.c_str());
        continue;
      }
      const auto gz_rep_type = this->declare_parameter(prefix + "gz_rep_type_name",
        PARAMETER_STRING);
      if (gz_rep_type.get_type() == PARAMETER_NOT_SET) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Bridge %s does not set required parameter gz_rep_type_name.", name.c_str());
        continue;
      }
    }
  }

  int heartbeat;
  this->get_parameter("subscription_heartbeat", heartbeat);
  if (heartbeat <= 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Invalid subscription_heartbeat [%d], it must be positive. Using default of %d ms.",
      heartbeat, kDefaultSubscriptionHeartbeatMs);
    heartbeat = kDefaultSubscriptionHeartbeatMs;
  }
  heartbeat_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(heartbeat),
    std::bind(&RosGzBridge::spin, this));
}

void RosGzBridge::spin()
{
  // Configure bridges only once, even if some or all of them failed to be
  // created, or if other bridges were already added through add_bridge().
  if (!bridges_configured_) {
    bridges_configured_ = true;
    std::string config_file;
    this->get_parameter("config_file", config_file);
    bool expand_names;
    this->get_parameter("expand_gz_topic_names", expand_names);
    const std::string ros_ns = this->get_namespace();
    const std::string ros_node_name = this->get_name();

    bool lazy;
    this->get_parameter("lazy", lazy);

    // Add bridges from config file
    if (!config_file.empty()) {
      auto entries = readFromYamlFile(config_file);
      for (auto & entry : entries) {
        if (expand_names) {
          entry.gz_topic_name = rclcpp::expand_topic_or_service_name(
            entry.gz_topic_name, ros_node_name, ros_ns, false);
        }
        entry.is_lazy = entry.is_lazy.value_or(lazy);
        if (entry.service_name.empty()) {
          this->add_bridge(entry);
        } else {
          this->add_service_bridge(
            entry.ros_type_name,
            entry.gz_req_type_name,
            entry.gz_rep_type_name,
            entry.service_name);
        }
      }
    }

    // Add bridges from parameters
    const auto names = this->get_parameter("bridge_names").as_string_array();
    for (const auto & name : names) {
      const auto prefix = "bridges." + name + ".";
      if (!this->get_parameter(prefix + "ros_topic_name").as_string().empty()) {
        const auto directionStr = this->get_parameter(prefix + "direction").as_string();
        BridgeDirection direction {BridgeDirection::NONE};
        if (directionStr == "NONE") {
          direction = BridgeDirection::NONE;
        } else if (directionStr == "BIDIRECTIONAL") {
          direction = BridgeDirection::BIDIRECTIONAL;
        } else if (directionStr == "GZ_TO_ROS") {
          direction = BridgeDirection::GZ_TO_ROS;
        } else if (directionStr == "ROS_TO_GZ") {
          direction = BridgeDirection::ROS_TO_GZ;
        } else {
          RCLCPP_ERROR(
            this->get_logger(),
            "Bridge %s defines unknown direction %s.",
            name.c_str(), directionStr.c_str());
          continue;
        }

        const auto qos_profile_str = this->get_parameter(prefix + "qos_profile").as_string();
        std::optional<rclcpp::QoS> qos_profile;
        if (!qos_profile_str.empty()) {
          try {
            qos_profile = parseQoS(qos_profile_str);
          } catch (const std::invalid_argument & e) {
            RCLCPP_ERROR(
              this->get_logger(),
              "Bridge %s defines unknown QoS profile %s.",
              name.c_str(), qos_profile_str.c_str());
            continue;
          }
        }

        const auto pub_queue_size_int = this->get_parameter(prefix + "publisher_queue").as_int();
        std::optional<size_t> pub_queue_size;
        if (pub_queue_size_int >= 0) {
          pub_queue_size = pub_queue_size_int;
        } else if (!qos_profile.has_value()) {
          pub_queue_size = kDefaultPublisherQueue;
        }

        const auto sub_queue_size_int = this->get_parameter(prefix + "subscriber_queue").as_int();
        std::optional<size_t> sub_queue_size;
        if (sub_queue_size_int >= 0) {
          sub_queue_size = sub_queue_size_int;
        } else if (!qos_profile.has_value()) {
          sub_queue_size = kDefaultSubscriberQueue;
        }

        BridgeConfig config {
          this->get_parameter(prefix + "ros_type_name").as_string(),
          this->get_parameter(prefix + "ros_topic_name").as_string(),
          this->get_parameter(prefix + "gz_type_name").as_string(),
          this->get_parameter(prefix + "gz_topic_name").as_string(),
          direction,
          sub_queue_size,
          pub_queue_size,
          this->get_parameter(prefix + "lazy").as_bool(),
          qos_profile,
          {},
          {},
          {},
          this->get_parameter(prefix + "frame_id").as_string()
        };
        if (expand_names) {
          config.gz_topic_name = rclcpp::expand_topic_or_service_name(
            config.gz_topic_name, ros_node_name, ros_ns, false);
        }

        this->add_bridge(config);
      } else {
        this->add_service_bridge(
          this->get_parameter(prefix + "ros_type_name").as_string(),
          this->get_parameter(prefix + "gz_req_type_name").as_string(),
          this->get_parameter(prefix + "gz_rep_type_name").as_string(),
          this->get_parameter(prefix + "service_name").as_string());
      }
    }
  }

  bool enable_automated_bridge = false;
  this->get_parameter("automated_bridge.enable", enable_automated_bridge);
  if (enable_automated_bridge) {
    create_automated_bridges();
  }

  for (auto & bridge : handles_) {
    bridge->Spin();
  }
}

void RosGzBridge::add_bridge(const BridgeConfig & input_config)
{
  // Resolve the laziness: if the caller left is_lazy as nullopt, inherit the
  // node-level "lazy" parameter so that the effective value is always explicit.
  BridgeConfig config = input_config;
  if (!config.is_lazy.has_value()) {
    bool node_lazy = kDefaultLazy;
    this->get_parameter("lazy", node_lazy);
    config.is_lazy = node_lazy;
  }
  bool gz_to_ros = false;
  bool ros_to_gz = false;

  if (config.direction == BridgeDirection::GZ_TO_ROS) {
    gz_to_ros = true;
  }

  if (config.direction == BridgeDirection::ROS_TO_GZ) {
    ros_to_gz = true;
  }

  if (config.direction == BridgeDirection::BIDIRECTIONAL) {
    ros_to_gz = true;
    gz_to_ros = true;
  }

  try {
    if (gz_to_ros) {
      RCLCPP_INFO(
        this->get_logger(),
        "Creating GZ->ROS Bridge: [%s (%s) -> %s (%s)] (Lazy %d)",
        config.gz_topic_name.c_str(), config.gz_type_name.c_str(),
        config.ros_topic_name.c_str(), config.ros_type_name.c_str(),
        config.is_lazy.value_or(kDefaultLazy));
      handles_.push_back(
        std::make_unique<ros_gz_bridge::BridgeHandleGzToRos>(
          shared_from_this(), gz_node_,
          config));

      handles_.back()->Start();
    }

    if (ros_to_gz) {
      RCLCPP_INFO(
        this->get_logger(),
        "Creating ROS->GZ Bridge: [%s (%s) -> %s (%s)] (Lazy %d)",
        config.ros_topic_name.c_str(), config.ros_type_name.c_str(),
        config.gz_topic_name.c_str(), config.gz_type_name.c_str(),
        config.is_lazy.value_or(kDefaultLazy));
      handles_.push_back(
        std::make_unique<ros_gz_bridge::BridgeHandleRosToGz>(
          shared_from_this(), gz_node_,
          config));

      handles_.back()->Start();
    }
  } catch (std::runtime_error & _e) {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to create a bridge for topic [%s] with ROS2 type [%s] "
      "to topic [%s] with Gazebo Transport type [%s]: %s",
      config.ros_topic_name.c_str(),
      config.ros_type_name.c_str(),
      config.gz_topic_name.c_str(),
      config.gz_type_name.c_str(),
      _e.what());
  }
}

void RosGzBridge::add_service_bridge(
  const std::string & ros_type_name,
  const std::string & gz_req_type_name,
  const std::string & gz_rep_type_name,
  const std::string & service_name)
{
  this->add_service_bridge(
    ros_type_name,
    gz_req_type_name,
    gz_rep_type_name,
    service_name,
    nullptr);
}

void RosGzBridge::add_service_bridge(
  const std::string & ros_type_name,
  const std::string & gz_req_type_name,
  const std::string & gz_rep_type_name,
  const std::string & service_name,
  std::shared_ptr<ServiceFactoryInterface> factory)
{
  try {
    RCLCPP_INFO(
      this->get_logger(),
      "Creating ROS->GZ service bridge [%s (%s -> %s/%s)]",
      service_name.c_str(), ros_type_name.c_str(),
      gz_req_type_name.c_str(), gz_rep_type_name.c_str());
    if (!factory) {
      factory = get_service_factory(ros_type_name, gz_req_type_name, gz_rep_type_name);
    }
    services_.push_back(factory->create_ros_service(shared_from_this(), gz_node_, service_name));
  } catch (std::runtime_error & _e) {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to create a bridge for service [%s] with ROS2 type [%s] "
      " and Gazebo types [%s/%s]: %s",
      service_name.c_str(), ros_type_name.c_str(),
      gz_req_type_name.c_str(), gz_rep_type_name.c_str(),
      _e.what());
  }
}

void RosGzBridge::create_automated_bridges()
{
  std::vector<gz::transport::TopicInfo> gz_topics;
  if (!gz_node_->AllTopicInfo(gz_topics)) {
    RCLCPP_WARN(this->get_logger(), "Failed to get all topic info");
  }

  for (const auto & gz_topic : gz_topics) {
    const auto gz_topic_name = gz_topic.topicName;
    // Skip topics that are already bridged or match any of the exclude patterns
    // or do not match any of the include patterns
    if (!should_bridge(gz_topic_name, true)) {
      continue;
    }

    // Get Gazebo topic info
    BridgeDirection direction {BridgeDirection::NONE};
    std::string gz_type_name;
    if (!get_gz_topic_info(gz_topic, gz_type_name, direction)) {
      continue;
    }

    // Get ROS topic info
    std::string ros_type_name;
    if (!get_ros_topic_info(gz_topic_name, ros_type_name, direction)) {
      continue;
    }

    // Get candidate ROS types for the Gazebo type
    std::vector<std::string> ros_candidate_types;
    if (!get_gz_to_ros_mapping(gz_type_name, ros_candidate_types)) {
      this->log_bridge_warning(
        BridgeWarningType::GZ_TO_ROS_MAPPING_NOT_FOUND, gz_topic_name,
        "topic", "", gz_type_name);
      continue;
    }

    if (auto mapping_it = std::find(ros_candidate_types.begin(),
              ros_candidate_types.end(), ros_type_name);
      mapping_it == ros_candidate_types.end())
    {
      this->log_bridge_warning(
          BridgeWarningType::ROS_GZ_TYPE_MISMATCH, gz_topic_name,
          "topic", ros_type_name, gz_type_name);
      continue;
    }

    BridgeConfig config;
    config.ros_type_name = ros_type_name;
    config.ros_topic_name = gz_topic_name;
    config.gz_type_name = gz_type_name;
    config.gz_topic_name = gz_topic_name;
    config.direction = direction;
    this->add_bridge(config);
  }

  std::vector<std::string> gz_services;
  gz_node_->ServiceList(gz_services);

  std::map<std::string, std::vector<std::string>> ros_services;
  if (!get_ros_services(ros_services)) {
    return;
  }

  for (const auto & gz_service : gz_services) {
    // Skip services that are already bridged or match any of the exclude patterns
    // or do not match any of the include patterns
    if (!should_bridge(gz_service, false)) {
      continue;
    }

    // Get Gazebo service info
    std::string gz_req_type_name, gz_rep_type_name;
    if (!get_gz_service_info(gz_service, gz_req_type_name, gz_rep_type_name)) {
      continue;
    }

    // Get ROS service info
    std::string ros_type_name;
    if (!get_ros_service_info(ros_services, gz_service, ros_type_name)) {
      continue;
    }

    std::shared_ptr<ServiceFactoryInterface> factory;
    try {
      factory = get_service_factory(ros_type_name,
                                    gz_req_type_name,
                                    gz_rep_type_name);
    } catch (std::runtime_error & _e) {
      this->log_bridge_warning(
        BridgeWarningType::ROS_GZ_TYPE_MISMATCH, gz_service, "service",
        ros_type_name, gz_req_type_name + "/" + gz_rep_type_name,
        _e.what());
      continue;
    }

    this->add_service_bridge(
      ros_type_name,
      gz_req_type_name,
      gz_rep_type_name,
      gz_service,
      factory);
  }
}

void RosGzBridge::set_automated_bridge_exclude_patterns(
  const std::vector<std::string> & raw_patterns)
{
  set_automated_bridge_patterns(raw_patterns, automated_bridge_exclude_patterns_);
}

void RosGzBridge::set_automated_bridge_include_patterns(
  const std::vector<std::string> & raw_patterns)
{
  set_automated_bridge_patterns(raw_patterns, automated_bridge_include_patterns_);
}

void RosGzBridge::set_automated_bridge_patterns(
  const std::vector<std::string> & patterns,
  std::optional<std::vector<std::regex>> & regex_patterns)
{
  if (patterns.empty()) {
    regex_patterns.reset();
    return;
  }

  regex_patterns.emplace();

  for (const auto & pattern : patterns) {
    try {
      regex_patterns->emplace_back(pattern);
    } catch (const std::regex_error & e) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Invalid regex pattern '%s': %s",
        pattern.c_str(), e.what());
    }
  }
}

bool RosGzBridge::should_bridge(const std::string & name, const bool is_topic)
{
  // Skip topics/services that are already bridged
  if (is_topic) {
    if (std::any_of(handles_.begin(), handles_.end(),
      [&name](const auto & handle) {
        // Manual bridge topic names may omit the leading '/', while AllTopicInfo()
        // always returns names with a leading '/'. Normalize them before comparing.
        auto topic_name = gz::transport::TopicUtils::AsValidTopic(
          handle->GetConfig().gz_topic_name);
        if (!topic_name.empty() && topic_name.front() != '/') {
          topic_name.insert(0, "/");
        }
        return topic_name == name;
      }))
    {
      return false;
    }
  } else {
    if (std::any_of(services_.begin(), services_.end(),
      [&name](const auto & service) {
        // Service names are already fully qualified, so no normalization is needed.
        return service->get_service_name() == name;
      }))
    {
      return false;
    }
  }

  // Skip topics/services that match any of the exclude patterns
  if (automated_bridge_exclude_patterns_ && std::any_of(
      automated_bridge_exclude_patterns_->begin(),
      automated_bridge_exclude_patterns_->end(),
      [&name](const auto & pattern) {
        return std::regex_match(name, pattern);
      }))
  {
    this->log_bridge_warning(
      BridgeWarningType::EXCLUDE_PATTERN_MATCHED, name, is_topic ? "topic" : "service");
    return false;
  }

  // If include patterns are specified, skip topics/services
  // that do not match any of the include patterns
  if (automated_bridge_include_patterns_ && !std::any_of(
      automated_bridge_include_patterns_->begin(),
      automated_bridge_include_patterns_->end(),
      [&name](const auto & pattern) {
        return std::regex_match(name, pattern);
      }))
  {
    this->log_bridge_warning(
      BridgeWarningType::INCLUDE_PATTERN_NOT_MATCHED, name, is_topic ? "topic" : "service");
    return false;
  }

  return true;
}


bool RosGzBridge::get_gz_topic_info(
  const gz::transport::TopicInfo & topic_info,
  std::string & gz_type_name,
  BridgeDirection & direction)
{
  std::vector<gz::transport::MessagePublisher> gz_publishers = topic_info.publishers;
  std::vector<gz::transport::MessagePublisher> gz_subscribers = topic_info.subscribers;
  std::string topic_name = topic_info.topicName;

  std::unordered_set<std::string> gz_publisher_types;
  for (const auto & pub : gz_publishers) {
    gz_publisher_types.insert(pub.MsgTypeName());
  }
  std::unordered_set<std::string> gz_subscriber_types;
  for (const auto & sub : gz_subscribers) {
    if (sub.MsgTypeName() != gz::transport::kGenericMessageType) {
      gz_subscriber_types.insert(sub.MsgTypeName());
    }
  }

  if ((gz_publisher_types.size() > 1 || gz_subscriber_types.size() > 1) ||
    (gz_publisher_types.size() == 0 && gz_subscriber_types.size() == 0) ||
    (gz_publisher_types.size() == 1 && gz_subscriber_types.size() == 1 &&
    *gz_publisher_types.begin() != *gz_subscriber_types.begin()))
  {
    this->log_bridge_warning(
      BridgeWarningType::GZ_TYPE_UNDETERMINED, topic_name);
    return false;
  } else if (gz_publisher_types.size() == 1 && gz_subscriber_types.size() == 1) {
    gz_type_name = *gz_publisher_types.begin();
    direction = BridgeDirection::BIDIRECTIONAL;
  } else if (gz_publisher_types.size() == 1 && gz_subscriber_types.size() == 0) {
    gz_type_name = *gz_publisher_types.begin();
    direction = BridgeDirection::GZ_TO_ROS;
  } else if (gz_publisher_types.size() == 0 && gz_subscriber_types.size() == 1) {
    gz_type_name = *gz_subscriber_types.begin();
    direction = BridgeDirection::ROS_TO_GZ;
  }
  return true;
}

bool RosGzBridge::get_ros_topic_info(
  const std::string & topic_name,
  std::string & ros_type_name,
  BridgeDirection & direction)
{
  std::vector<rclcpp::TopicEndpointInfo> ros_publishers;
  std::vector<rclcpp::TopicEndpointInfo> ros_subscribers;
  try {
    if (direction == BridgeDirection::ROS_TO_GZ) {
      ros_publishers = this->get_publishers_info_by_topic(topic_name);
    } else if (direction == BridgeDirection::GZ_TO_ROS) {
      ros_subscribers = this->get_subscriptions_info_by_topic(topic_name);
    } else if (direction == BridgeDirection::BIDIRECTIONAL) {
      ros_publishers = this->get_publishers_info_by_topic(topic_name);
      ros_subscribers = this->get_subscriptions_info_by_topic(topic_name);
    }
  } catch(const std::exception & e) {
    this->log_bridge_warning(
      BridgeWarningType::ROS_TYPE_DISCOVERY_FAILED, topic_name,
      "topic", "", "", e.what());
    return false;
  }

  std::unordered_set<std::string> ros_publisher_types;
  for (const auto & pub : ros_publishers) {
    ros_publisher_types.insert(pub.topic_type());
  }
  std::unordered_set<std::string> ros_subscriber_types;
  for (const auto & sub : ros_subscribers) {
    ros_subscriber_types.insert(sub.topic_type());
  }

  if (ros_publisher_types.size() == 0 && ros_subscriber_types.size() == 0) {
    return false;
  }

  if ((ros_publisher_types.size() > 1 || ros_subscriber_types.size() > 1) ||
    (ros_publisher_types.size() == 1 && ros_subscriber_types.size() == 1 &&
    *ros_publisher_types.begin() != *ros_subscriber_types.begin()))
  {
    this->log_bridge_warning(
      BridgeWarningType::ROS_TYPE_UNDETERMINED, topic_name);
    return false;
  } else if (ros_publisher_types.size() == 1) {
    ros_type_name = *ros_publisher_types.begin();
  } else if (ros_publisher_types.size() == 0) {
    ros_type_name = *ros_subscriber_types.begin();
  }

  if (direction == BridgeDirection::BIDIRECTIONAL) {
    if (ros_publisher_types.size() == 0) {
      direction = BridgeDirection::GZ_TO_ROS;
    } else if (ros_subscriber_types.size() == 0) {
      direction = BridgeDirection::ROS_TO_GZ;
    }
  }
  return true;
}

bool RosGzBridge::get_gz_service_info(
  const std::string & service_name,
  std::string & gz_req_type_name,
  std::string & gz_rep_type_name)
{
  std::vector<gz::transport::ServicePublisher> gz_services_publishers;
  if (!gz_node_->ServiceInfo(service_name, gz_services_publishers)) {
    return false;
  }

  std::set<std::pair<std::string, std::string>> service_types;
  for (const auto & pub : gz_services_publishers) {
    service_types.insert(
      {pub.ReqTypeName(), pub.RepTypeName()});
  }

  if (service_types.size() != 1) {
    this->log_bridge_warning(
      BridgeWarningType::GZ_TYPE_UNDETERMINED, service_name, "service");
    return false;
  }

  gz_req_type_name = service_types.begin()->first;
  gz_rep_type_name = service_types.begin()->second;

  return true;
}

bool RosGzBridge::get_ros_service_info(
  const std::map<std::string, std::vector<std::string>> & ros_services,
  const std::string & service_name, std::string & ros_type_name)
{
  const auto ros_service = ros_services.find(service_name);
  if (ros_service == ros_services.end()) {
    return false;
  }

  std::set<std::string> ros_service_types(
    ros_service->second.begin(),
    ros_service->second.end());

  if (ros_service_types.size() != 1) {
    this->log_bridge_warning(
      BridgeWarningType::ROS_TYPE_UNDETERMINED, service_name, "service");
    return false;
  }

  ros_type_name = *ros_service_types.begin();
  return true;
}

bool RosGzBridge::get_ros_services(
  std::map<std::string, std::vector<std::string>> & ros_services)
{
  ros_services.clear();

  try {
    const auto graph = this->get_node_graph_interface();
    const auto nodes = graph->get_node_names_and_namespaces();

    for (const auto & node : nodes) {
      try {
        const auto services =
          graph->get_client_names_and_types_by_node(node.first, node.second);

        for (const auto & service : services) {
          auto & types = ros_services[service.first];
          types.insert(types.end(), service.second.begin(), service.second.end());
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          this->get_logger(),
          "Failed to get ROS service names and types for node [%s] in namespace [%s]: %s",
          node.first.c_str(), node.second.c_str(), e.what());
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to get ROS service names and types: %s", e.what());
    return false;
  }

  return true;
}

void RosGzBridge::log_bridge_warning(
  const BridgeWarningType & warning_type,
  const std::string & name,
  const std::string & resource_type,
  const std::string & ros_type_name,
  const std::string & gz_type_name,
  const std::string & extra_info)
{
  const auto warning_key = resource_type + ":" + name;
  auto it = bridge_warnings_.find(warning_key);
  if (it == bridge_warnings_.end() || it->second != warning_type) {
    bridge_warnings_[warning_key] = warning_type;
    switch (warning_type) {
      case BridgeWarningType::NONE:
        break;
      case BridgeWarningType::GZ_TYPE_UNDETERMINED:
        RCLCPP_WARN(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "found multiple or no Gazebo message types.",
          resource_type.c_str(), name.c_str());
        break;
      case BridgeWarningType::GZ_TO_ROS_MAPPING_NOT_FOUND:
        RCLCPP_WARN(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "no mapping found for Gazebo message type [%s] .",
          resource_type.c_str(), name.c_str(), gz_type_name.c_str());
        break;
      case BridgeWarningType::ROS_TYPE_DISCOVERY_FAILED:
        RCLCPP_WARN(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "failed to discover ROS %s info for it: %s",
          resource_type.c_str(), name.c_str(),
          resource_type.c_str(), extra_info.c_str());
        break;
      case BridgeWarningType::ROS_TYPE_UNDETERMINED:
        RCLCPP_WARN(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "found multiple ROS message types.",
          resource_type.c_str(), name.c_str());
        break;
      case BridgeWarningType::ROS_GZ_TYPE_MISMATCH:
        RCLCPP_WARN(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "mismatch between the detected "
          "Gazebo message type [%s] and ROS message type [%s]%s%s",
          resource_type.c_str(), name.c_str(),
          gz_type_name.c_str(), ros_type_name.c_str(),
          extra_info.empty() ? "." : ": ", extra_info.c_str());
        break;
      case BridgeWarningType::EXCLUDE_PATTERN_MATCHED:
        RCLCPP_DEBUG(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "matches an exclusion pattern.",
          resource_type.c_str(), name.c_str());
        break;
      case BridgeWarningType::INCLUDE_PATTERN_NOT_MATCHED:
        RCLCPP_DEBUG(
          this->get_logger(),
          "Skipping automated bridge for %s [%s] : "
          "does not match any inclusion pattern.",
          resource_type.c_str(), name.c_str());
        break;
    }
  }
}

}  // namespace ros_gz_bridge

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ros_gz_bridge::RosGzBridge)
