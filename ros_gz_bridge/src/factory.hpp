// Copyright 2018 Open Source Robotics Foundation, Inc.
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

#ifndef FACTORY_HPP_
#define FACTORY_HPP_

#include <array>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <gz/transport/Node.hh>
#include <gz/transport/SubscribeOptions.hh>

// include ROS 2
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription_options.hpp>

#include "factory_interface.hpp"

template<class T, class = void>
struct has_header : std::false_type
{
};

template<class T>
struct has_header<T, std::void_t<decltype(T::header)>>: std::true_type
{
};

namespace ros_gz_bridge
{

template<typename ROS_T, typename GZ_T>
class Factory : public FactoryInterface
{
public:
  Factory(
    const std::string & ros_type_name, const std::string & gz_type_name)
  : ros_type_name_(ros_type_name),
    gz_type_name_(gz_type_name)
  {}

  virtual ~Factory() {}

  rclcpp::PublisherBase::SharedPtr
  create_ros_publisher(
    rclcpp::Node::SharedPtr ros_node,
    const std::string & topic_name,
    const rclcpp::QoS & qos)
  {
    // Allow QoS overriding
    auto options = rclcpp::PublisherOptions();
    options.qos_overriding_options = rclcpp::QosOverridingOptions {
      {
        rclcpp::QosPolicyKind::Deadline,
        rclcpp::QosPolicyKind::Depth,
        rclcpp::QosPolicyKind::Durability,
        rclcpp::QosPolicyKind::History,
        rclcpp::QosPolicyKind::Liveliness,
        rclcpp::QosPolicyKind::Reliability
      },
    };

    std::shared_ptr<rclcpp::Publisher<ROS_T>> publisher =
      ros_node->create_publisher<ROS_T>(topic_name, qos, options);
    return publisher;
  }

  gz::transport::Node::Publisher
  create_gz_publisher(
    std::shared_ptr<gz::transport::Node> gz_node,
    const std::string & topic_name,
    size_t /*queue_size*/)
  {
    return gz_node->Advertise<GZ_T>(topic_name);
  }

  rclcpp::SubscriptionBase::SharedPtr
  create_ros_subscriber(
    rclcpp::Node::SharedPtr ros_node,
    const std::string & topic_name,
    const rclcpp::QoS & qos,
    gz::transport::Node::Publisher & gz_pub)
  {
    // Was this published by one of my own publishers? We compare
    // the sender's GID against the GIDs we collected from the bridge node's
    // publishers at subscription creation time. If it matches, we drop the
    // message to prevent a loop.
    auto self_pub_gids =
      std::make_shared<std::vector<std::array<uint8_t, RMW_GID_STORAGE_SIZE>>>();
    for (const auto & info : ros_node->get_publishers_info_by_topic(topic_name)) {
      if (info.node_name() == ros_node->get_name() &&
        info.node_namespace() == ros_node->get_namespace())
      {
        self_pub_gids->push_back(info.endpoint_gid());
      }
    }

    auto ros_type = ros_type_name_;
    auto gz_type = gz_type_name_;
    auto logger = ros_node->get_logger();
    std::function<void(std::shared_ptr<const ROS_T>, const rclcpp::MessageInfo &)> fn =
      [self_pub_gids, gz_pub, ros_type, gz_type, logger](
      std::shared_ptr<const ROS_T> ros_msg,
      const rclcpp::MessageInfo & msg_info) mutable
      {
        // Skip messages published by this bridge node to prevent loops.
        const auto & sender_gid = msg_info.get_rmw_message_info().publisher_gid;
        for (const auto & gid : *self_pub_gids) {
          if (std::memcmp(sender_gid.data, gid.data(), RMW_GID_STORAGE_SIZE) == 0) {
            return;
          }
        }
        ros_callback(ros_msg, gz_pub, ros_type, gz_type, logger);
      };

    auto options = rclcpp::SubscriptionOptions();
    // Allow QoS overriding
    options.qos_overriding_options =
      rclcpp::QosOverridingOptions::with_default_policies();
    std::shared_ptr<rclcpp::Subscription<ROS_T>> subscription =
      ros_node->create_subscription<ROS_T>(topic_name, qos, fn, options);
    return subscription;
  }

  gz::transport::Node::Subscriber
  create_gz_subscriber(
    std::shared_ptr<gz::transport::Node> node,
    const std::string & topic_name,
    size_t /*queue_size*/,
    rclcpp::PublisherBase::SharedPtr ros_pub,
    const BridgeHandleGzToRosParameters & gz_to_ros_parameters,
    std::shared_ptr<GzCallbackGuard> callback_guard) override
  {
    auto pub = std::dynamic_pointer_cast<rclcpp::Publisher<ROS_T>>(ros_pub);
    if (pub == nullptr) {
      return {};
    }
    // Gazebo Transport runs this callback on its own thread from a copy of its
    // handler list, so it can still be running after Unsubscribe() or after the
    // bridge is gone. It therefore holds the publisher weakly, and only touches it
    // while holding the guard that the bridge handle closes before it lets go of the
    // publisher. Otherwise the last reference to the publisher could be dropped
    // here, after rclcpp has shut down.
    std::weak_ptr<rclcpp::Publisher<ROS_T>> weak_pub = pub;
    std::function<void(const GZ_T &)> subCb =
      [weak_pub, callback_guard, gz_to_ros_parameters](const GZ_T & _msg)
      {
        callback_guard->Run(
          [&]
          {
            if (auto locked_pub = weak_pub.lock()) {
              gz_callback(_msg, locked_pub, gz_to_ros_parameters);
            }
          });
      };

    // Ignore messages that are published from this bridge.
    gz::transport::SubscribeOptions opts;
    opts.SetIgnoreLocalMessages(true);
    // Return a per-subscription handle so that stopping this bridge does not
    // unsubscribe other bridges sharing the same node and Gazebo topic.
    return node->CreateSubscriber(topic_name, subCb, opts);
  }

protected:
  static
  void ros_callback(
    std::shared_ptr<const ROS_T> ros_msg,
    gz::transport::Node::Publisher & gz_pub,
    const std::string & ros_type_name,
    const std::string & gz_type_name,
    const rclcpp::Logger & logger)
  {
    GZ_T gz_msg;
    convert_ros_to_gz(*ros_msg, gz_msg);
    gz_pub.Publish(gz_msg);
    RCLCPP_INFO_ONCE(
      logger,
      "Passing message from ROS %s to Gazebo %s (showing msg only once per type)",
      ros_type_name.c_str(), gz_type_name.c_str());
  }

  static
  void gz_callback(
    const GZ_T & gz_msg,
    std::shared_ptr<rclcpp::Publisher<ROS_T>> ros_pub,
    const BridgeHandleGzToRosParameters & gz_to_ros_parameters)
  {
    // Publish by unique_ptr, not const ref: with intra-process comms enabled,
    // publish(const T &) first makes a full heap copy of the message.
    auto ros_msg = std::make_unique<ROS_T>();
    convert_gz_to_ros(gz_msg, *ros_msg);
    if constexpr (has_header<ROS_T>::value) {
      if (gz_to_ros_parameters.override_timestamps_with_wall_time) {
        auto now = std::chrono::system_clock::now().time_since_epoch();
        auto ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
        // Integer math: converting ns to double loses precision and can make
        // nanosec negative.
        constexpr int64_t kNsPerSec = 1000000000;
        ros_msg->header.stamp.sec = static_cast<int32_t>(ns / kNsPerSec);
        ros_msg->header.stamp.nanosec = static_cast<uint32_t>(ns % kNsPerSec);
      }
      if (!gz_to_ros_parameters.override_frame_id.empty()) {
        ros_msg->header.frame_id = gz_to_ros_parameters.override_frame_id;
      }
    }
    ros_pub->publish(std::move(ros_msg));
  }

public:
  // since convert functions call each other for sub messages they must be
  // public defined outside of the class
  static
  void
  convert_ros_to_gz(
    const ROS_T & ros_msg,
    GZ_T & gz_msg);
  static
  void
  convert_gz_to_ros(
    const GZ_T & gz_msg,
    ROS_T & ros_msg);

private:
  std::string ros_type_name_;
  std::string gz_type_name_;
};

}  // namespace ros_gz_bridge

#endif  // FACTORY_HPP_
