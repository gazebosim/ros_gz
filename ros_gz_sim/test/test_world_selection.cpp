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

#include <gz/msgs/stringmsg_v.pb.h>
#include <unistd.h>

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/srv/delete_entity.hpp>
#include <ros_gz_interfaces/srv/set_entity_pose.hpp>
#include <ros_gz_interfaces/srv/spawn_entity.hpp>

#include <ros_gz_sim/delete_entity.hpp>
#include <ros_gz_sim/set_entity_pose.hpp>
#include <ros_gz_sim/spawn_entity.hpp>

#include "world_selection.hpp"

using namespace std::chrono_literals;

// Not a real operation and unique, so that the tests can't see the services of a
// bridge or of another instance of this test
const std::string kOperation = "test_world_selection_" + std::to_string(getpid());  // NOLINT

constexpr char kNodeName[] = "test_tool";

// Reports a list of worlds as a Gazebo server does
class FakeGazebo
{
public:
  explicit FakeGazebo(const std::vector<std::string> & worlds)
  : worlds_(worlds)
  {
    std::function<bool(gz::msgs::StringMsg_V &)> cb =
      [this](gz::msgs::StringMsg_V & res) -> bool {
        for (const auto & world : worlds_) {
          res.add_data(world);
        }
        return true;
      };
    EXPECT_TRUE(node_.Advertise("/gazebo/worlds", cb));
  }

private:
  std::vector<std::string> worlds_;
  gz::transport::Node node_;
};

class WorldSelectionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override
  {
    default_service_.reset();
    ros2_node_.reset();
    rclcpp::shutdown();
  }

  // Offers the ROS service of the world `default`
  void offer_default_service(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  {
    ros2_node_ = std::make_shared<rclcpp::Node>("fake_bridge", options);
    default_service_ = ros2_node_->create_service<ros_gz_interfaces::srv::SetEntityPose>(
      "/world/default/" + kOperation,
      [](
        const ros_gz_interfaces::srv::SetEntityPose::Request::SharedPtr,
        ros_gz_interfaces::srv::SetEntityPose::Response::SharedPtr) {});
  }

  bool wait_for_default_service()
  {
    return wait_for_ros_service(*ros2_node_, "/world/default/" + kOperation, 10s);
  }

  // Returns the message of the error thrown when selecting a world
  std::string selection_error(
    const std::function<GazeboReport()> & query = query_gazebo,
    const std::chrono::milliseconds & timeout = 100ms)
  {
    try {
      ADD_FAILURE() << "Selected [" <<
        select_world_name("", kOperation, kNodeName, timeout, query) << "]";
    } catch (const std::runtime_error & e) {
      return e.what();
    }
    return "";
  }

  rclcpp::Node::SharedPtr ros2_node_;
  rclcpp::Service<ros_gz_interfaces::srv::SetEntityPose>::SharedPtr default_service_;
};

TEST_F(WorldSelectionTest, ExplicitWorldTakesPrecedence) {
  FakeGazebo gazebo({"discovered"});
  offer_default_service();
  EXPECT_EQ(select_world_name("explicit", kOperation, kNodeName), "explicit");
}

TEST_F(WorldSelectionTest, DiscoversWorld) {
  FakeGazebo gazebo({"shapes"});
  // The service of the world `default` must not matter
  offer_default_service();
  EXPECT_EQ(select_world_name("", kOperation, kNodeName), "shapes");
}

TEST_F(WorldSelectionTest, DiscoversDefaultWorld) {
  FakeGazebo gazebo({"default"});
  EXPECT_EQ(select_world_name("", kOperation, kNodeName), "default");
}

TEST_F(WorldSelectionTest, WaitsForGazebo) {
  auto selection = std::async(
    std::launch::async, [] {return select_world_name("", kOperation, kNodeName);});
  EXPECT_EQ(selection.wait_for(500ms), std::future_status::timeout);
  FakeGazebo gazebo({"shapes"});
  EXPECT_EQ(selection.get(), "shapes");
}

TEST_F(WorldSelectionTest, FailsWithoutGazebo) {
  const std::string error = selection_error();
  EXPECT_NE(error.find("No Gazebo server was found"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWithoutWorlds) {
  FakeGazebo gazebo({});
  const std::string error = selection_error();
  EXPECT_NE(error.find("did not report any world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWithSeveralWorlds) {
  FakeGazebo gazebo({"first", "second"});
  const std::string error = selection_error();
  EXPECT_NE(error.find("[first] [second]"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWithSeveralServers) {
  FakeGazebo gazebo1({"first"});
  FakeGazebo gazebo2({"second"});
  const std::string error = selection_error();
  EXPECT_NE(error.find("Several Gazebo servers"), std::string::npos) << error;
}

// The tools used to work with the world `default` without Gazebo Transport
TEST_F(WorldSelectionTest, UsesDefaultServiceWithoutGazebo) {
  offer_default_service();
  EXPECT_EQ(select_world_name("", kOperation, kNodeName, 100ms), "default");
}

// Known ambiguity is an error, even if the service of `default` exists. The long
// timeout checks that it is reported immediately.
TEST_F(WorldSelectionTest, FailsWithSeveralWorldsAndDefaultService) {
  FakeGazebo gazebo({"first", "default"});
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const auto start = std::chrono::steady_clock::now();
  const std::string error = selection_error(query_gazebo, 60s);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 30s);
  EXPECT_NE(error.find("[first] [default]"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWithSeveralServersAndDefaultService) {
  FakeGazebo gazebo1({"default"});
  FakeGazebo gazebo2({"second"});
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const auto start = std::chrono::steady_clock::now();
  const std::string error = selection_error(query_gazebo, 60s);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 30s);
  EXPECT_NE(error.find("Several Gazebo servers"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, CountsServers) {
  gz::transport::Node node;
  EXPECT_EQ(count_gz_servers(node, "/gazebo/worlds"), std::nullopt);
  EXPECT_EQ(count_gz_servers(node, "@"), std::nullopt);
  FakeGazebo gazebo1({"first"});
  EXPECT_EQ(count_gz_servers(node, "/gazebo/worlds"), 1u);
  FakeGazebo gazebo2({"second"});
  EXPECT_EQ(count_gz_servers(node, "/gazebo/worlds"), 2u);
}

// A world can't be trusted while the number of servers is unknown
TEST_F(WorldSelectionTest, FailsWithUnknownNumberOfServers) {
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const std::string error = selection_error(
    [] {return GazeboReport{true, {"shapes"}, std::nullopt};});
  EXPECT_NE(error.find("[shapes], but it is unknown"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, RetriesUntilNumberOfServersIsKnown) {
  int queries = 0;
  const auto query = [&queries]() -> GazeboReport {
      return {true, {"shapes"}, ++queries < 3 ? std::nullopt : std::optional<size_t>(1)};
    };
  EXPECT_EQ(select_world_name("", kOperation, kNodeName, 30s, query), "shapes");
  EXPECT_EQ(queries, 3);
}

// A server that is still starting must not be mistaken for a missing one
TEST_F(WorldSelectionTest, WaitsForStartingServerDespiteDefaultService) {
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  int queries = 0;
  const auto query = [&queries]() -> GazeboReport {
      switch (++queries) {
        case 1: return {false, {}, std::nullopt};  // Not found yet
        case 2: return {false, {}, 1};  // Found, but no answer yet
        case 3: return {true, {}, 1};  // No worlds yet
        default: return {true, {"shapes"}, 1};
      }
    };
  EXPECT_EQ(select_world_name("", kOperation, kNodeName, 30s, query), "shapes");
}

// The world of a server that was found is unknown, so it may not be `default`
TEST_F(WorldSelectionTest, FailsWithoutWorldsAndDefaultService) {
  FakeGazebo gazebo({});
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const std::string error = selection_error();
  EXPECT_NE(error.find("did not report any world"), std::string::npos) << error;
  EXPECT_NE(error.find("--world"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWithUnusableServerAndDefaultService) {
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const std::vector<GazeboReport> reports{
    {false, {}, 1},  // Found, but the requests fail
    {true, {}, 1},  // No worlds
    {true, {}, std::nullopt},  // No worlds, and unknown to the discovery
  };
  for (const auto & report : reports) {
    const std::string error = selection_error([&report] {return report;});
    EXPECT_NE(error.find("did not report any world"), std::string::npos) << error;
  }
}

TEST_F(WorldSelectionTest, FailsWhenServerDisappearsDespiteDefaultService) {
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  int queries = 0;
  const std::string error = selection_error(
    [&queries]() -> GazeboReport {
      return {false, {}, ++queries == 1 ? std::optional<size_t>(1) : std::nullopt};
    }, 1s);
  EXPECT_GT(queries, 1);
  EXPECT_NE(error.find("did not report any world"), std::string::npos) << error;
}

// The tool's client follows remappings, so they apply to the fallback as well
class RemappedWorldSelectionTest : public WorldSelectionTest
{
protected:
  void SetUp() override
  {
    const std::string remapping = "/world/default/" + kOperation + ":=/remapped/" + kOperation;
    const char * argv[] = {"test", "--ros-args", "-r", remapping.c_str()};
    rclcpp::init(4, argv);
  }
};

TEST_F(RemappedWorldSelectionTest, UsesRemappedDefaultService) {
  offer_default_service();
  ASSERT_TRUE(wait_for_ros_service(*ros2_node_, "/remapped/" + kOperation, 10s));
  EXPECT_EQ(select_world_name("", kOperation, kNodeName, 100ms), "default");
}

TEST_F(RemappedWorldSelectionTest, IgnoresServiceThatIsRemappedAway) {
  offer_default_service(rclcpp::NodeOptions().use_global_arguments(false));
  ASSERT_TRUE(wait_for_default_service());
  const std::string error = selection_error();
  EXPECT_NE(error.find("No Gazebo server was found"), std::string::npos) << error;
}

TEST_F(WorldSelectionTest, FailsWhenInterrupted) {
  offer_default_service();
  ASSERT_TRUE(wait_for_default_service());
  const std::string error = selection_error(
    [] {
      rclcpp::shutdown();
      return GazeboReport{};
    }, 30s);
  EXPECT_NE(error.find("Interrupted"), std::string::npos) << error;
}

TEST(NodeRemappingTest, IgnoresRulesOfOtherNodes) {
  const std::string service = "/world/default/" + kOperation;
  const std::string remapping = "other_node:" + service + ":=/remapped/" + kOperation;
  const char * argv[] = {"test", "--ros-args", "-r", remapping.c_str()};
  rclcpp::init(4, argv);
  {
    rclcpp::Node bridge("fake_bridge");
    auto offered = bridge.create_service<ros_gz_interfaces::srv::SetEntityPose>(
      service, [](
        const ros_gz_interfaces::srv::SetEntityPose::Request::SharedPtr,
        ros_gz_interfaces::srv::SetEntityPose::Response::SharedPtr) {});
    EXPECT_EQ(
      select_world_name("", kOperation, kNodeName, 0ms, [] {return GazeboReport{};}), "default");
  }
  rclcpp::shutdown();
}

// Gives access to the name of the service that a tool calls
template<typename ToolT>
class ToolService : public ToolT
{
public:
  std::string name() const {return this->client_->get_service_name();}
};

// Checks that the fallback looks for the service that the tool calls. That is the
// only service offered, and its name is unique.
template<typename ToolT, typename ServiceT>
void check_remappings(const std::string & node_name, const std::string & operation)
{
  const std::string service = "/world/default/" + operation;
  const std::string target = "remapped_" + std::to_string(getpid()) + "/" + operation;
  struct Case
  {
    std::vector<std::string> rules;
    std::string expected_service;
  };
  const std::vector<Case> cases{
    // For all nodes
    {{service + ":=/" + target}, "/" + target},
    // For the node of the tool
    {{node_name + ":" + service + ":=/" + target}, "/" + target},
    // The node is renamed, and rules use its new name
    {{"__node:=renamed", "renamed:" + service + ":=/" + target}, "/" + target},
    {{node_name + ":__node:=renamed", "renamed:" + service + ":=/" + target}, "/" + target},
    // The node is in a namespace, which completes the relative name
    {{"__ns:=/ns", service + ":=" + target}, "/ns/" + target},
    {{node_name + ":__ns:=/ns", node_name + ":" + service + ":=" + target}, "/ns/" + target},
  };

  for (const auto & test_case : cases) {
    std::vector<const char *> argv{"test", "--ros-args"};
    std::string trace = node_name;
    for (const auto & rule : test_case.rules) {
      argv.insert(argv.end(), {"-r", rule.c_str()});
      trace += " " + rule;
    }
    SCOPED_TRACE(trace);
    rclcpp::init(static_cast<int>(argv.size()), argv.data());
    {
      EXPECT_EQ(ToolService<ToolT>().name(), test_case.expected_service);
      rclcpp::Node bridge("fake_bridge", rclcpp::NodeOptions().use_global_arguments(false));
      auto offered = bridge.create_service<ServiceT>(
        test_case.expected_service, [](
          const typename ServiceT::Request::SharedPtr, typename ServiceT::Response::SharedPtr) {});
      try {
        EXPECT_EQ(
          select_world_name("", operation, node_name, 0ms, [] {return GazeboReport{};}),
          "default");
      } catch (const std::runtime_error & e) {
        ADD_FAILURE() << e.what();
      }
    }
    rclcpp::shutdown();
  }
}

TEST(NodeRemappingTest, SpawnEntity) {
  check_remappings<EntitySpawner, ros_gz_interfaces::srv::SpawnEntity>(
    "entity_spawner", "create");
}

TEST(NodeRemappingTest, DeleteEntity) {
  check_remappings<EntityDeleter, ros_gz_interfaces::srv::DeleteEntity>(
    "entity_deleter", "remove");
}

TEST(NodeRemappingTest, SetEntityPose) {
  check_remappings<EntityPoseSetter, ros_gz_interfaces::srv::SetEntityPose>(
    "entity_pose_setter", "set_pose");
}

int main(int argc, char ** argv)
{
  // Don't talk to a Gazebo server running on this network
  const std::string partition = "test_world_selection_" + std::to_string(getpid());
  setenv("GZ_PARTITION", partition.c_str(), 1);
  setenv("GZ_IP", "127.0.0.1", 1);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
