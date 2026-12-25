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
//
#include <memory>

#include "bridge_handle_gz_to_ros.hpp"

namespace ros_gz_bridge
{

BridgeHandleGzToRos::BridgeHandleGzToRos(
  rclcpp::Node::SharedPtr ros_node,
  std::shared_ptr<gz::transport::Node> gz_node,
  const BridgeConfig & config)
: BridgeHandle(ros_node, gz_node, config)
{
  auto node = this->RosNode();
  node->get_parameter(
    "override_timestamps_with_wall_time",
    gz_to_ros_parameters_.override_timestamps_with_wall_time);
  node->get_parameter(
    "override_frame_id",
    gz_to_ros_parameters_.override_frame_id);
}

BridgeHandleGzToRos::~BridgeHandleGzToRos()
{
  // Same as stopping: wait for a Gazebo callback that is still running, and drop
  // the subscription, before the publisher member is released.
  this->StopSubscriber();
}

size_t BridgeHandleGzToRos::NumSubscriptions() const
{
  // Return number of ROS subscriptions
  size_t valid_subscriptions = 0;

  if (this->ros_publisher_ != nullptr) {
    // Use info_by_topic rather than get_subscription_count
    // to filter out potential bidirectional bridge
    auto node = this->RosNode();
    auto topic_info = node->get_subscriptions_info_by_topic(
      this->config_.ros_topic_name);

    for (auto & topic : topic_info) {
      if (topic.node_name() == node->get_name()) {
        continue;
      }
      valid_subscriptions++;
    }
  }

  return valid_subscriptions;
}

bool BridgeHandleGzToRos::HasPublisher() const
{
  return this->ros_publisher_ != nullptr;
}

void BridgeHandleGzToRos::StartPublisher()
{
  // Start ROS publisher
  this->ros_publisher_ = this->factory_->create_ros_publisher(
    this->RosNode(),
    this->config_.ros_topic_name,
    this->config_.PublisherQoS());
}

bool BridgeHandleGzToRos::HasSubscriber() const
{
  // Return Gazebo subscriber status
  return this->gz_subscriber_ != nullptr;
}

void BridgeHandleGzToRos::StartSubscriber()
{
  if (!this->config_.frame_id.empty()) {
    this->gz_to_ros_parameters_.override_frame_id = this->config_.frame_id;
  }
  // Start Gazebo subscriber
  this->callback_guard_ = std::make_shared<GzCallbackGuard>();
  this->factory_->create_gz_subscriber(
    this->gz_node_,
    this->config_.gz_topic_name,
    this->config_.subscriber_queue_size.value_or(kDefaultSubscriberQueue),
    this->ros_publisher_,
    this->gz_to_ros_parameters_,
    this->callback_guard_);

  this->gz_subscriber_ = this->gz_node_;
}

void BridgeHandleGzToRos::StopSubscriber()
{
  // Stop Gazebo subscriber
  if (!this->gz_subscriber_) {
    return;
  }

  // Gazebo Transport does not wait for a callback that is already running when
  // it unsubscribes. Close the guard first (it blocks until that callback
  // returns) and do not hold it while calling into Gazebo Transport.
  if (this->callback_guard_) {
    this->callback_guard_->Close();
  }

  this->gz_subscriber_->Unsubscribe(this->config_.gz_topic_name);
  this->gz_subscriber_.reset();
}

}  // namespace ros_gz_bridge
