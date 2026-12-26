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

#include <gtest/gtest.h>

#include <ros_gz_bridge/convert/ros_gz_interfaces.hpp>

// A more specific set of tests for the ros_gz_interfaces/msg/ParamVec to
// to verify behaviors that couldn't easily be captured by the generic test framework
struct RosToGzTest : public ::testing::Test
{
  using ParameterValue = rcl_interfaces::msg::ParameterValue;
  using ParameterType = rcl_interfaces::msg::ParameterType;

  using Any = gz::msgs::Any;
  using Any_ValueType = gz::msgs::Any_ValueType;

  using ParamVec = ros_gz_interfaces::msg::ParamVec;
  using Param = gz::msgs::Param;

  Param gz_msg;
  ParamVec ros_msg;
};

constexpr const char * kParamNotSetName = "notset_param";

constexpr const char * kParamBoolName = "bool_param";
constexpr auto kParamBoolValue = true;

constexpr const char * kParamIntName = "int_param";
constexpr auto kParamIntValue = 15;

constexpr const char * kParamDoubleName = "double_param";
constexpr auto kParamDoubleValue = 16.0;

constexpr const char * kParamStringName = "string_param";
constexpr const char * kParamStringValue = "foo";

TEST_F(RosToGzTest, FlatParameters)
{
  {
    rcl_interfaces::msg::Parameter param;
    param.name = kParamNotSetName;
    param.value.type = ParameterType::PARAMETER_NOT_SET;
    ros_msg.params.push_back(param);
  }
  {
    rcl_interfaces::msg::Parameter param;
    param.name = kParamBoolName;
    param.value.type = ParameterType::PARAMETER_BOOL;
    param.value.bool_value = kParamBoolValue;
    ros_msg.params.push_back(param);
  }
  {
    rcl_interfaces::msg::Parameter param;
    param.name = kParamIntName;
    param.value.type = ParameterType::PARAMETER_INTEGER;
    param.value.integer_value = kParamIntValue;
    ros_msg.params.push_back(param);
  }
  {
    rcl_interfaces::msg::Parameter param;
    param.name = kParamDoubleName;
    param.value.type = ParameterType::PARAMETER_DOUBLE;
    param.value.double_value = kParamDoubleValue;
    ros_msg.params.push_back(param);
  }
  {
    rcl_interfaces::msg::Parameter param;
    param.name = kParamStringName;
    param.value.type = ParameterType::PARAMETER_STRING;
    param.value.string_value = kParamStringValue;
    ros_msg.params.push_back(param);
  }

  ros_gz_bridge::convert_ros_to_gz(ros_msg, gz_msg);

  ASSERT_EQ(5u, gz_msg.params().size());

  ASSERT_NE(gz_msg.params().end(), gz_msg.params().find(kParamNotSetName));
  EXPECT_EQ(Any_ValueType::Any_ValueType_NONE, gz_msg.params().at(kParamNotSetName).type());

  ASSERT_NE(gz_msg.params().end(), gz_msg.params().find(kParamBoolName));
  EXPECT_EQ(Any_ValueType::Any_ValueType_BOOLEAN, gz_msg.params().at(kParamBoolName).type());
  EXPECT_EQ(kParamBoolValue, gz_msg.params().at(kParamBoolName).bool_value());

  ASSERT_NE(gz_msg.params().end(), gz_msg.params().find(kParamIntName));
  EXPECT_EQ(Any_ValueType::Any_ValueType_INT32, gz_msg.params().at(kParamIntName).type());
  EXPECT_EQ(kParamIntValue, gz_msg.params().at(kParamIntName).int_value());

  ASSERT_NE(gz_msg.params().end(), gz_msg.params().find(kParamDoubleName));
  EXPECT_EQ(Any_ValueType::Any_ValueType_DOUBLE, gz_msg.params().at(kParamDoubleName).type());
  EXPECT_EQ(kParamDoubleValue, gz_msg.params().at(kParamDoubleName).double_value());

  ASSERT_NE(gz_msg.params().end(), gz_msg.params().find(kParamStringName));
  EXPECT_EQ(Any_ValueType::Any_ValueType_STRING, gz_msg.params().at(kParamStringName).type());
  EXPECT_EQ(kParamStringValue, gz_msg.params().at(kParamStringName).string_value());
}

using GzToRosTest = RosToGzTest;

TEST_F(GzToRosTest, FlatParameters)
{
  auto * params = gz_msg.mutable_params();
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_NONE);
    (*params)[kParamNotSetName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_DOUBLE);
    param.set_double_value(kParamDoubleValue);
    (*params)[kParamDoubleName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_INT32);
    param.set_int_value(kParamIntValue);
    (*params)[kParamIntName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_STRING);
    param.set_string_value(kParamStringValue);
    (*params)[kParamStringName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_BOOLEAN);
    param.set_bool_value(kParamBoolValue);
    (*params)[kParamBoolName] = param;
  }

  ros_gz_bridge::convert_gz_to_ros(gz_msg, ros_msg);

  ASSERT_EQ(5u, ros_msg.params.size());

  // ROS doesn't store as a map, so we need to iterate the entries
  for (size_t ii = 0; ii < 5; ++ii) {
    auto toCheck = ros_msg.params[ii];

    if (toCheck.name == kParamNotSetName) {
      continue;
    } else if (toCheck.name == kParamDoubleName) {
      EXPECT_EQ(kParamDoubleValue, toCheck.value.double_value);
    } else if (toCheck.name == kParamIntName) {
      EXPECT_EQ(kParamIntValue, toCheck.value.integer_value);
    } else if (toCheck.name == kParamStringName) {
      EXPECT_EQ(kParamStringValue, toCheck.value.string_value);
    } else if (toCheck.name == kParamBoolName) {
      EXPECT_EQ(kParamBoolValue, toCheck.value.bool_value);
    }
  }
}

TEST_F(GzToRosTest, ChildParameters)
{
  auto * root_params = gz_msg.mutable_params();
  auto * child1_params = gz_msg.mutable_children()->Add()->mutable_params();
  auto * child2_params = gz_msg.mutable_children()->Add()->mutable_params();

  auto * child3 = gz_msg.mutable_children()->Add();
  EXPECT_NE(nullptr, child3);
  auto * child3_params = child3->mutable_params();
  EXPECT_NE(nullptr, child3_params);
  auto * child3_child = child3->mutable_children()->Add();
  EXPECT_NE(nullptr, child3_child);
  auto * child3_child_params = child3_child->mutable_params();
  EXPECT_NE(nullptr, child3_child_params);

  /// Build a tree of parameters (5 in total)
  /// Root
  /// Parameters: [ NoneType ],
  /// Children: [
  ///   1: Parameters [Int32],
  ///   2: Parameters [Double] ,
  ///   3: Parameters [String],
  //       Children: [
  //        Parameters [ Boolean ],
  //  ]

  {
    // One parameter in root namespace
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_NONE);
    (*root_params)[kParamNotSetName] = param;
  }
  {
    // First child parameter
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_INT32);
    param.set_int_value(kParamIntValue);
    (*child1_params)[kParamIntName] = param;
  }
  {
    // Second child parameter
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_DOUBLE);
    param.set_double_value(kParamDoubleValue);
    (*child2_params)[kParamDoubleName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_STRING);
    param.set_string_value(kParamStringValue);
    (*child3_params)[kParamStringName] = param;
  }
  {
    Any param;
    param.set_type(Any_ValueType::Any_ValueType_BOOLEAN);
    param.set_bool_value(kParamBoolValue);
    (*child3_child_params)[kParamBoolName] = param;
  }

  ros_gz_bridge::convert_gz_to_ros(gz_msg, ros_msg);

  ASSERT_EQ(5u, ros_msg.params.size());

  EXPECT_EQ(kParamNotSetName, ros_msg.params[0].name);

  EXPECT_EQ("child_0/int_param", ros_msg.params[1].name);
  EXPECT_EQ(kParamIntValue, ros_msg.params[1].value.integer_value);

  EXPECT_EQ("child_1/double_param", ros_msg.params[2].name);
  EXPECT_EQ(kParamDoubleValue, ros_msg.params[2].value.double_value);

  EXPECT_EQ("child_2/string_param", ros_msg.params[3].name);
  EXPECT_EQ(kParamStringValue, ros_msg.params[3].value.string_value);

  EXPECT_EQ("child_2/child_0/bool_param", ros_msg.params[4].name);
  EXPECT_EQ(kParamBoolValue, ros_msg.params[4].value.bool_value);
}

TEST(EntityWrenchTest, GzRosGzRoundTripPreservesForceOffset)
{
  gz::msgs::EntityWrench gz_in;
  gz_in.mutable_entity()->set_name("link");
  gz_in.mutable_entity()->set_type(gz::msgs::Entity::LINK);
  gz_in.mutable_wrench()->mutable_force()->set_x(1.0);
  gz_in.mutable_wrench()->mutable_force()->set_y(2.0);
  gz_in.mutable_wrench()->mutable_force()->set_z(3.0);
  gz_in.mutable_wrench()->mutable_torque()->set_x(0.1);
  gz_in.mutable_wrench()->mutable_force_offset()->set_x(0.5);
  gz_in.mutable_wrench()->mutable_force_offset()->set_y(-0.25);
  gz_in.mutable_wrench()->mutable_force_offset()->set_z(0.75);

  ros_gz_interfaces::msg::EntityWrench ros_mid;
  ros_gz_bridge::convert_gz_to_ros(gz_in, ros_mid);

  gz::msgs::EntityWrench gz_out;
  ros_gz_bridge::convert_ros_to_gz(ros_mid, gz_out);

  EXPECT_EQ(gz_in.entity().name(), gz_out.entity().name());
  EXPECT_DOUBLE_EQ(gz_in.wrench().force().y(), gz_out.wrench().force().y());
  EXPECT_DOUBLE_EQ(gz_in.wrench().torque().x(), gz_out.wrench().torque().x());

  ASSERT_TRUE(gz_out.wrench().has_force_offset());
  EXPECT_DOUBLE_EQ(0.5, gz_out.wrench().force_offset().x());
  EXPECT_DOUBLE_EQ(-0.25, gz_out.wrench().force_offset().y());
  EXPECT_DOUBLE_EQ(0.75, gz_out.wrench().force_offset().z());
}

TEST(EntityWrenchTest, RosGzRosRoundTripPreservesForceOffset)
{
  ros_gz_interfaces::msg::EntityWrench ros_in;
  ros_in.entity.name = "link";
  ros_in.entity.type = ros_gz_interfaces::msg::Entity::LINK;
  ros_in.wrench.force.z = 3.0;
  ros_in.force_offset.x = 0.5;
  ros_in.force_offset.y = -0.25;
  ros_in.force_offset.z = 0.75;

  gz::msgs::EntityWrench gz_mid;
  ros_gz_bridge::convert_ros_to_gz(ros_in, gz_mid);
  EXPECT_DOUBLE_EQ(0.5, gz_mid.wrench().force_offset().x());
  EXPECT_DOUBLE_EQ(-0.25, gz_mid.wrench().force_offset().y());
  EXPECT_DOUBLE_EQ(0.75, gz_mid.wrench().force_offset().z());

  ros_gz_interfaces::msg::EntityWrench ros_out;
  ros_gz_bridge::convert_gz_to_ros(gz_mid, ros_out);
  EXPECT_EQ(ros_in.force_offset, ros_out.force_offset);
  EXPECT_EQ(ros_in.wrench, ros_out.wrench);
}

TEST(EntityWrenchTest, MissingForceOffsetIsZero)
{
  gz::msgs::EntityWrench gz_in;
  gz_in.mutable_wrench()->mutable_force()->set_x(1.0);
  ASSERT_FALSE(gz_in.wrench().has_force_offset());

  ros_gz_interfaces::msg::EntityWrench ros_out;
  ros_gz_bridge::convert_gz_to_ros(gz_in, ros_out);
  EXPECT_EQ(0.0, ros_out.force_offset.x);
  EXPECT_EQ(0.0, ros_out.force_offset.y);
  EXPECT_EQ(0.0, ros_out.force_offset.z);
}
