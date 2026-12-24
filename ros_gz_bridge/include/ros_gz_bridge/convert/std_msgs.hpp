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

#ifndef ROS_GZ_BRIDGE__CONVERT__STD_MSGS_HPP_
#define ROS_GZ_BRIDGE__CONVERT__STD_MSGS_HPP_

// Gazebo Msgs
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/color.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/header.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/msgs/int32_v.pb.h>
#include <gz/msgs/int64_v.pb.h>
#include <gz/msgs/uint32.pb.h>
#include <gz/msgs/stringmsg.pb.h>

// ROS 2 messages
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <ros_gz_bridge/convert_decl.hpp>

namespace ros_gz_bridge
{

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Bool & ros_msg,
  gz::msgs::Boolean & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Boolean & gz_msg,
  std_msgs::msg::Bool & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::ColorRGBA & ros_msg,
  gz::msgs::Color & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Color & gz_msg,
  std_msgs::msg::ColorRGBA & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Empty & ros_msg,
  gz::msgs::Empty & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Empty & gz_msg,
  std_msgs::msg::Empty & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::UInt32 & ros_msg,
  gz::msgs::UInt32 & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::UInt32 & gz_msg,
  std_msgs::msg::UInt32 & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Float32 & ros_msg,
  gz::msgs::Float & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Float & gz_msg,
  std_msgs::msg::Float32 & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Float64 & ros_msg,
  gz::msgs::Double & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Double & gz_msg,
  std_msgs::msg::Float64 & ros_msg);

// The gz vector messages below have no layout. Going from ROS to gz the
// layout is dropped and the data before data_offset is skipped. Going from gz
// to ROS the layout is set to a single dimension with size and stride equal to
// the data length and data_offset 0.
template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Float32MultiArray & ros_msg,
  gz::msgs::Float_V & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Float_V & gz_msg,
  std_msgs::msg::Float32MultiArray & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Float64MultiArray & ros_msg,
  gz::msgs::Double_V & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Double_V & gz_msg,
  std_msgs::msg::Float64MultiArray & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Int32MultiArray & ros_msg,
  gz::msgs::Int32_V & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Int32_V & gz_msg,
  std_msgs::msg::Int32MultiArray & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Int64MultiArray & ros_msg,
  gz::msgs::Int64_V & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Int64_V & gz_msg,
  std_msgs::msg::Int64MultiArray & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Header & ros_msg,
  gz::msgs::Header & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Header & gz_msg,
  std_msgs::msg::Header & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::Int32 & ros_msg,
  gz::msgs::Int32 & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::Int32 & gz_msg,
  std_msgs::msg::Int32 & ros_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_ros_to_gz(
  const std_msgs::msg::String & ros_msg,
  gz::msgs::StringMsg & gz_msg);

template<>
ROS_GZ_BRIDGE_VISIBLE void
convert_gz_to_ros(
  const gz::msgs::StringMsg & gz_msg,
  std_msgs::msg::String & ros_msg);

}  // namespace ros_gz_bridge

#endif  // ROS_GZ_BRIDGE__CONVERT__STD_MSGS_HPP_
