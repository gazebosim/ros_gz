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

#ifndef BRIDGE_HANDLE_GZ_TO_ROS_HPP_
#define BRIDGE_HANDLE_GZ_TO_ROS_HPP_

#include <memory>

#include <gz/transport/Node.hh>
#include <rclcpp/subscription_base.hpp>

#include "bridge_handle.hpp"
#include "bridge_handle_gz_to_ros_parameters.hpp"
#include "gz_callback_guard.hpp"

namespace ros_gz_bridge
{

/// \brief Create a Gazebo to ROS Bridge
///
/// Bridge is from Gazebo Subscription (input) to ROS Publisher (output)
class BridgeHandleGzToRos : public BridgeHandle
{
public:
  /// \brief Constructor
  BridgeHandleGzToRos(
    rclcpp::Node::SharedPtr ros_node,
    std::shared_ptr<gz::transport::Node> gz_node,
    const BridgeConfig & config);

  /// \brief Destructor
  ~BridgeHandleGzToRos() override;

protected:
  /// \brief Documentation inherited
  size_t NumSubscriptions() const override;

  /// \brief Documentation inherited
  bool HasPublisher() const override;

  /// \brief Documentation inherited
  void StartPublisher() override;

  /// \brief Documentation inherited
  bool HasSubscriber() const override;

  /// \brief Documentation inherited
  void StartSubscriber() override;

  /// \brief Documentation inherited
  void StopSubscriber() override;

protected:
  /// \brief Gazebo subscriber, valid when subscriber active
  gz::transport::Node::Subscriber gz_subscriber_;

  /// \brief Whether a failure to subscribe to Gazebo was already logged.
  /// Lazy bridges retry on every heartbeat, so this avoids logging each time.
  bool gz_subscriber_error_logged_ = false;

  /// \brief ROS publisher, populated when publisher active
  ///
  /// The Gazebo callback only holds this weakly and uses it under callback_guard_.
  /// Close callback_guard_ before releasing or replacing it on any path (see
  /// StopSubscriber): otherwise a Gazebo thread running the callback can end up
  /// holding the last reference and destroy the publisher on that thread.
  rclcpp::PublisherBase::SharedPtr ros_publisher_ = {nullptr};

  /// \brief Shared with the Gazebo callback; closed before the publisher is released.
  /// A new guard is made for every subscription, so a lazy bridge can restart.
  std::shared_ptr<GzCallbackGuard> callback_guard_ = {nullptr};

  /// \brief GZ to ROS parameters
  BridgeHandleGzToRosParameters gz_to_ros_parameters_;
};

}  // namespace ros_gz_bridge

#endif  // BRIDGE_HANDLE_GZ_TO_ROS_HPP_
