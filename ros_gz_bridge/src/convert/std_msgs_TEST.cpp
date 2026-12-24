// Copyright 2026 Open Source Robotics Foundation, Inc.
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

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <vector>

#include <ros_gz_bridge/convert/std_msgs.hpp>

// The gz vector messages have no layout. Going from ROS to gz the layout is
// dropped, and going from gz to ROS a plain 1-D layout is filled in.

template<typename RosT, typename GzT>
struct ArrayPair
{
  using Ros = RosT;
  using Gz = GzT;
  using Value = typename RosT::_data_type::value_type;
};

template<typename T>
std::vector<T> testValues();

template<>
std::vector<float> testValues<float>()
{
  return {1.5f, -2.25f, 3.0f};
}

template<>
std::vector<double> testValues<double>()
{
  return {0.1, -2.5e100, 3.0};
}

template<>
std::vector<int32_t> testValues<int32_t>()
{
  return {1, -2, std::numeric_limits<int32_t>::max()};
}

template<>
std::vector<int64_t> testValues<int64_t>()
{
  return {1, -2, std::numeric_limits<int64_t>::max()};
}

template<typename PairT>
class MultiArrayTest : public ::testing::Test
{
};

using MultiArrayPairs = ::testing::Types<
  ArrayPair<std_msgs::msg::Float32MultiArray, gz::msgs::Float_V>,
  ArrayPair<std_msgs::msg::Float64MultiArray, gz::msgs::Double_V>,
  ArrayPair<std_msgs::msg::Int32MultiArray, gz::msgs::Int32_V>,
  ArrayPair<std_msgs::msg::Int64MultiArray, gz::msgs::Int64_V>>;
TYPED_TEST_SUITE(MultiArrayTest, MultiArrayPairs);

TYPED_TEST(MultiArrayTest, RosToGz)
{
  using Value = typename TypeParam::Value;
  const auto values = testValues<Value>();

  typename TypeParam::Ros ros_msg;
  ros_msg.layout.dim.resize(2);
  ros_msg.layout.dim[0].label = "rows";
  ros_msg.layout.dim[0].size = 1;
  ros_msg.layout.dim[0].stride = 3;
  ros_msg.layout.dim[1].label = "cols";
  ros_msg.layout.dim[1].size = 3;
  ros_msg.layout.dim[1].stride = 3;
  ros_msg.data = values;

  // Stale data in the output message must be replaced, not appended to.
  typename TypeParam::Gz gz_msg;
  gz_msg.add_data(Value{42});

  ros_gz_bridge::convert_ros_to_gz(ros_msg, gz_msg);

  ASSERT_EQ(static_cast<int>(values.size()), gz_msg.data_size());
  for (size_t i = 0; i < values.size(); ++i) {
    EXPECT_EQ(values[i], gz_msg.data(static_cast<int>(i)));
  }
}

TYPED_TEST(MultiArrayTest, RosToGzDataOffset)
{
  using Value = typename TypeParam::Value;
  const auto values = testValues<Value>();

  typename TypeParam::Ros ros_msg;
  ros_msg.data = values;
  ros_msg.layout.data_offset = 1;

  typename TypeParam::Gz gz_msg;
  ros_gz_bridge::convert_ros_to_gz(ros_msg, gz_msg);

  ASSERT_EQ(2, gz_msg.data_size());
  EXPECT_EQ(values[1], gz_msg.data(0));
  EXPECT_EQ(values[2], gz_msg.data(1));

  // An offset past the end leaves nothing to send.
  ros_msg.layout.data_offset = 4;
  ros_gz_bridge::convert_ros_to_gz(ros_msg, gz_msg);
  EXPECT_EQ(0, gz_msg.data_size());
}

TYPED_TEST(MultiArrayTest, GzToRos)
{
  using Value = typename TypeParam::Value;
  const auto values = testValues<Value>();

  typename TypeParam::Gz gz_msg;
  for (const auto & v : values) {
    gz_msg.add_data(v);
  }

  // Stale layout and data in the output message must be replaced.
  typename TypeParam::Ros ros_msg;
  ros_msg.layout.dim.resize(2);
  ros_msg.layout.dim[0].label = "stale";
  ros_msg.layout.data_offset = 7;
  ros_msg.data = {Value{42}};

  ros_gz_bridge::convert_gz_to_ros(gz_msg, ros_msg);

  EXPECT_EQ(values, ros_msg.data);
  ASSERT_EQ(1u, ros_msg.layout.dim.size());
  EXPECT_TRUE(ros_msg.layout.dim[0].label.empty());
  EXPECT_EQ(values.size(), ros_msg.layout.dim[0].size);
  EXPECT_EQ(values.size(), ros_msg.layout.dim[0].stride);
  EXPECT_EQ(0u, ros_msg.layout.data_offset);
}

TYPED_TEST(MultiArrayTest, GzToRosEmpty)
{
  typename TypeParam::Gz gz_msg;
  typename TypeParam::Ros ros_msg;

  ros_gz_bridge::convert_gz_to_ros(gz_msg, ros_msg);

  EXPECT_TRUE(ros_msg.data.empty());
  ASSERT_EQ(1u, ros_msg.layout.dim.size());
  EXPECT_EQ(0u, ros_msg.layout.dim[0].size);
  EXPECT_EQ(0u, ros_msg.layout.dim[0].stride);
  EXPECT_EQ(0u, ros_msg.layout.data_offset);
}
