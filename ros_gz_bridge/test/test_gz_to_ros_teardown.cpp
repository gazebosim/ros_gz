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

// Tearing down a Gazebo-to-ROS bridge while Gazebo messages are still arriving
// (https://github.com/gazebosim/ros_gz/issues/1056): once the handle is gone, the
// Gazebo thread must not be left holding the ROS publisher.

#include <gtest/gtest.h>

#include <gz/msgs/stringmsg.pb.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <thread>

#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "bridge_handle_gz_to_ros.hpp"
#include "bridge_handle_gz_to_ros_parameters.hpp"
#include "get_factory.hpp"
#include "gz_callback_guard.hpp"

namespace
{
using std::chrono_literals::operator""ms;

constexpr char kTopic[] = "/gz_to_ros_teardown";

class TestHandle : public ros_gz_bridge::BridgeHandleGzToRos
{
public:
  using ros_gz_bridge::BridgeHandleGzToRos::BridgeHandleGzToRos;

  std::weak_ptr<rclcpp::PublisherBase> Publisher() const {return ros_publisher_;}
};

ros_gz_bridge::BridgeConfig MakeConfig()
{
  ros_gz_bridge::BridgeConfig config;
  config.ros_topic_name = kTopic;
  config.gz_topic_name = kTopic;
  config.ros_type_name = "std_msgs/msg/String";
  config.gz_type_name = "gz.msgs.StringMsg";
  config.direction = ros_gz_bridge::BridgeDirection::GZ_TO_ROS;
  config.is_lazy = false;
  return config;
}

// The bridge ignores messages published from its own process, so the Gazebo
// side has to be another process. Forked before anything here starts a thread.
pid_t StartGzPublisher()
{
  const pid_t parent = getpid();
  pid_t pid = fork();
  if (pid == 0) {
    // Do not outlive the test binary if it dies before it can kill this process.
    prctl(PR_SET_PDEATHSIG, SIGKILL);
    if (getppid() != parent) {
      _exit(1);
    }
    gz::transport::Node node;
    auto pub = node.Advertise<gz::msgs::StringMsg>(kTopic);
    gz::msgs::StringMsg msg;
    // Large enough that the bridge spends a good part of its time inside the callback.
    msg.set_data(std::string(8 << 20, 'x'));
    while (getppid() == parent) {
      pub.Publish(msg);
      std::this_thread::sleep_for(1ms);
    }
    _exit(0);
  }
  return pid;
}
}  // namespace

class GzToRosTeardownTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // A partition of our own, so that nothing else on this machine is heard.
    ::setenv("GZ_PARTITION", ("ros_gz_bridge_teardown_" + std::to_string(::getpid())).c_str(), 1);
    // Fork first: the child must not inherit threads started by rclcpp or Gazebo.
    publisher_pid_ = StartGzPublisher();
    ASSERT_GT(publisher_pid_, 0);
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
    if (publisher_pid_ > 0) {
      ::kill(publisher_pid_, SIGKILL);
      ::waitpid(publisher_pid_, nullptr, 0);
    }
  }

  static pid_t publisher_pid_;
};

pid_t GzToRosTeardownTest::publisher_pid_ = -1;

// The Gazebo callback made by the factory must not keep the publisher alive: Gazebo
// Transport may still hold (a copy of) it on its own thread after the bridge is gone.
TEST_F(GzToRosTeardownTest, TheFactoryCallbackHoldsThePublisherWeakly)
{
  constexpr char kFactoryTopic[] = "/gz_to_ros_teardown_factory";
  auto ros_node = std::make_shared<rclcpp::Node>("gz_to_ros_teardown_factory");
  auto gz_node = std::make_shared<gz::transport::Node>();
  auto factory = ros_gz_bridge::get_factory("std_msgs/msg/String", "gz.msgs.StringMsg");

  auto publisher = factory->create_ros_publisher(ros_node, kFactoryTopic, rclcpp::QoS(1));
  std::weak_ptr<rclcpp::PublisherBase> weak_publisher = publisher;
  factory->create_gz_subscriber(
    gz_node, kFactoryTopic, 1, publisher, ros_gz_bridge::BridgeHandleGzToRosParameters{},
    std::make_shared<ros_gz_bridge::GzCallbackGuard>());

  // The Gazebo subscription is still registered on gz_node here.
  publisher.reset();
  EXPECT_TRUE(weak_publisher.expired()) << "the Gazebo callback holds the ROS publisher";
}

// The Gazebo node outlives the handle here, as it does while a handle is torn down
// inside the bridge node. Nothing keeps the publisher alive but the handle.
TEST_F(GzToRosTeardownTest, DestroyingTheHandleReleasesThePublisher)
{
  auto ros_node = std::make_shared<rclcpp::Node>("gz_to_ros_teardown_basic");
  auto gz_node = std::make_shared<gz::transport::Node>();

  auto handle = std::make_shared<TestHandle>(ros_node, gz_node, MakeConfig());
  handle->Start();
  auto publisher = handle->Publisher();
  ASSERT_FALSE(publisher.expired());

  handle.reset();
  EXPECT_TRUE(publisher.expired()) << "something still holds the ROS publisher after the handle "
    "is gone; a Gazebo callback would release it on the Gazebo thread";
}

// Same, with Gazebo messages flowing into the callback while the handle is destroyed.
TEST_F(GzToRosTeardownTest, DestroyingTheHandleWhileMessagesArriveReleasesThePublisher)
{
  auto ros_node = std::make_shared<rclcpp::Node>("gz_to_ros_teardown_stream");
  auto gz_node = std::make_shared<gz::transport::Node>();

  std::atomic<int> received{0};
  auto sub_node = std::make_shared<rclcpp::Node>("gz_to_ros_teardown_listener");
  auto subscription = sub_node->create_subscription<std_msgs::msg::String>(
    kTopic, rclcpp::QoS(1).best_effort(),
    [&received](std_msgs::msg::String::ConstSharedPtr) {++received;});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(sub_node);

  constexpr int kRounds = 40;
  std::mt19937 rng(1);
  std::uniform_int_distribution<int> delay_us(0, 30000);
  for (int round = 0; round < kRounds; ++round) {
    auto handle = std::make_shared<TestHandle>(ros_node, gz_node, MakeConfig());
    handle->Start();
    auto publisher = handle->Publisher();

    // Wait until messages are going through the callback.
    const int before = received;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (received == before && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some(10ms);
    }
    ASSERT_GT(received, before) << "round " << round << ": no message reached the bridge";

    // Destroy the handle at a different point of the message cycle each round, so that
    // some rounds land inside a running callback.
    std::this_thread::sleep_for(std::chrono::microseconds(delay_us(rng)));

    handle.reset();
    ASSERT_TRUE(publisher.expired()) << "round " << round << ": the publisher outlived the handle";
  }
}
