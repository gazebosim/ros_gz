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

#include "convert/utils.hpp"
#include "ros_gz_bridge/convert/builtin_interfaces.hpp"
#include "ros_gz_bridge/convert/std_msgs.hpp"

namespace ros_gz_bridge
{

namespace
{
// gz vector messages carry no layout, so describe the data as one dimension.
void fill_1d_layout(std_msgs::msg::MultiArrayLayout & layout, size_t size)
{
  std_msgs::msg::MultiArrayDimension dim;
  dim.size = static_cast<uint32_t>(size);
  dim.stride = static_cast<uint32_t>(size);
  layout.dim.assign(1, dim);
  layout.data_offset = 0;
}

// The elements before data_offset are padding, so they are not sent.
template<typename RosT, typename GzT>
void multi_array_to_gz_vector(const RosT & ros_msg, GzT & gz_msg)
{
  gz_msg.clear_data();
  for (size_t i = ros_msg.layout.data_offset; i < ros_msg.data.size(); ++i) {
    gz_msg.add_data(ros_msg.data[i]);
  }
}

template<typename GzT, typename RosT>
void gz_vector_to_multi_array(const GzT & gz_msg, RosT & ros_msg)
{
  ros_msg.data.assign(gz_msg.data().begin(), gz_msg.data().end());
  fill_1d_layout(ros_msg.layout, ros_msg.data.size());
}
}  // namespace

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Bool & ros_msg,
  gz::msgs::Boolean & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Boolean & gz_msg,
  std_msgs::msg::Bool & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::ColorRGBA & ros_msg,
  gz::msgs::Color & gz_msg)
{
  gz_msg.set_r(ros_msg.r);
  gz_msg.set_g(ros_msg.g);
  gz_msg.set_b(ros_msg.b);
  gz_msg.set_a(ros_msg.a);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Color & gz_msg,
  std_msgs::msg::ColorRGBA & ros_msg)
{
  ros_msg.r = gz_msg.r();
  ros_msg.g = gz_msg.g();
  ros_msg.b = gz_msg.b();
  ros_msg.a = gz_msg.a();
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Empty &,
  gz::msgs::Empty &)
{
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Empty &,
  std_msgs::msg::Empty &)
{
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::UInt32 & ros_msg,
  gz::msgs::UInt32 & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::UInt32 & gz_msg,
  std_msgs::msg::UInt32 & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Float32 & ros_msg,
  gz::msgs::Float & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Float & gz_msg,
  std_msgs::msg::Float32 & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Float64 & ros_msg,
  gz::msgs::Double & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Double & gz_msg,
  std_msgs::msg::Float64 & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Float32MultiArray & ros_msg,
  gz::msgs::Float_V & gz_msg)
{
  multi_array_to_gz_vector(ros_msg, gz_msg);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Float_V & gz_msg,
  std_msgs::msg::Float32MultiArray & ros_msg)
{
  gz_vector_to_multi_array(gz_msg, ros_msg);
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Float64MultiArray & ros_msg,
  gz::msgs::Double_V & gz_msg)
{
  multi_array_to_gz_vector(ros_msg, gz_msg);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Double_V & gz_msg,
  std_msgs::msg::Float64MultiArray & ros_msg)
{
  gz_vector_to_multi_array(gz_msg, ros_msg);
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Int32MultiArray & ros_msg,
  gz::msgs::Int32_V & gz_msg)
{
  multi_array_to_gz_vector(ros_msg, gz_msg);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Int32_V & gz_msg,
  std_msgs::msg::Int32MultiArray & ros_msg)
{
  gz_vector_to_multi_array(gz_msg, ros_msg);
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Int64MultiArray & ros_msg,
  gz::msgs::Int64_V & gz_msg)
{
  multi_array_to_gz_vector(ros_msg, gz_msg);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Int64_V & gz_msg,
  std_msgs::msg::Int64MultiArray & ros_msg)
{
  gz_vector_to_multi_array(gz_msg, ros_msg);
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Header & ros_msg,
  gz::msgs::Header & gz_msg)
{
  convert_ros_to_gz(ros_msg.stamp, *gz_msg.mutable_stamp());
  auto newPair = gz_msg.add_data();
  newPair->set_key("frame_id");
  newPair->add_value(ros_msg.frame_id);
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::Int32 & ros_msg,
  gz::msgs::Int32 & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Int32 & gz_msg,
  std_msgs::msg::Int32 & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::Header & gz_msg,
  std_msgs::msg::Header & ros_msg)
{
  convert_gz_to_ros(gz_msg.stamp(), ros_msg.stamp);
  for (auto i = 0; i < gz_msg.data_size(); ++i) {
    auto aPair = gz_msg.data(i);
    if (aPair.key() == "frame_id" && aPair.value_size() > 0) {
      ros_msg.frame_id = frame_id_gz_to_ros(aPair.value(0));
    }
  }
}

template<>
void
convert_ros_to_gz(
  const std_msgs::msg::String & ros_msg,
  gz::msgs::StringMsg & gz_msg)
{
  gz_msg.set_data(ros_msg.data);
}

template<>
void
convert_gz_to_ros(
  const gz::msgs::StringMsg & gz_msg,
  std_msgs::msg::String & ros_msg)
{
  ros_msg.data = gz_msg.data();
}

}  // namespace ros_gz_bridge
