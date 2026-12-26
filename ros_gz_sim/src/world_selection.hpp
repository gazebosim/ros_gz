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

#ifndef WORLD_SELECTION_HPP_
#define WORLD_SELECTION_HPP_

#include <gz/msgs/stringmsg_v.pb.h>

#include <chrono>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>

/// \brief Wait until a ROS service shows up in the ROS graph.
/// \param[in] node Node used to query the graph.
/// \param[in] service Fully qualified service name.
/// \param[in] timeout Maximum time to wait.
/// \return True if the service exists.
inline bool wait_for_ros_service(
  const rclcpp::Node & node, const std::string & service,
  const std::chrono::milliseconds & timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (rclcpp::ok()) {
    if (node.get_service_names_and_types().count(service) > 0) {
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

/// \brief What is known about the running Gazebo servers.
struct GazeboReport
{
  bool answered{false};             ///< True if a server answered the request.
  std::vector<std::string> worlds;  ///< Worlds of the server that answered.
  std::optional<size_t> servers;    ///< Number of servers, empty if unknown.
};

/// \brief Count the Gazebo Transport nodes that offer a service.
/// \param[in] gz_node Node used to query Gazebo Transport.
/// \param[in] service Service name.
/// \return Number of nodes, or std::nullopt if there is no information about the
/// service. That doesn't prove that nobody offers it.
inline std::optional<size_t> count_gz_servers(
  const gz::transport::Node & gz_node, const std::string & service)
{
  std::vector<gz::transport::ServicePublisher> servers;
  if (!gz_node.ServiceInfo(service, servers) || servers.empty()) {
    return std::nullopt;
  }
  return servers.size();
}

/// \brief Ask Gazebo for its worlds once.
/// \return The report.
inline GazeboReport query_gazebo()
{
  const std::string service{"/gazebo/worlds"};
  const unsigned int timeout_ms{2000};
  gz::transport::Node gz_node;
  gz::msgs::StringMsg_V worlds_msg;
  bool result{false};

  GazeboReport report;
  report.answered = gz_node.Request(service, timeout_ms, worlds_msg, result);
  if (report.answered && result) {
    report.worlds.assign(worlds_msg.data().begin(), worlds_msg.data().end());
  }
  // Only one server answers the request, so check if there are others
  report.servers = count_gz_servers(gz_node, service);
  return report;
}

/// \brief Select the world whose ROS services an entity tool should call.
///
/// An explicitly requested world always wins. Otherwise Gazebo is asked, and its
/// world is used only if a single server runs a single world. Several worlds or
/// servers are an error.
///
/// If no Gazebo server is found before the timeout, the world `default` is used as
/// long as its ROS service exists: the tools used to support only that world,
/// possibly from a host without access to Gazebo Transport. This isn't done
/// earlier because Gazebo may still be starting with another world, nor if a server
/// was found but didn't report its world, because it may be another one.
///
/// Unlike `retrieve_world_name()`, this never picks one of several worlds and
/// doesn't wait forever.
/// \param[in] requested_world World requested by the user, empty if none.
/// \param[in] operation Last part of the service name, e.g. `set_pose`.
/// \param[in] node_name Name of the tool's node, before remapping. The lookup uses a
/// temporary node with the same name, so that the same remapping rules apply to both.
/// \param[in] timeout How long to wait for Gazebo to report its worlds.
/// \param[in] query Function that asks Gazebo for its worlds.
/// \return The world name.
/// \throws std::runtime_error if the world can't be determined.
inline std::string select_world_name(
  const std::string & requested_world, const std::string & operation,
  const std::string & node_name,
  const std::chrono::milliseconds & timeout = std::chrono::seconds(30),
  const std::function<GazeboReport()> & query = query_gazebo)
{
  if (!requested_world.empty()) {
    return requested_world;
  }

  const auto error = [](const std::string & problem) {
      return std::runtime_error(
        "Could not determine the world name. " + problem + " Use --world to select one.");
    };
  rclcpp::Node ros2_node(node_name);
  // The tool's client is subject to remappings, so look for the service it will use
  const std::string default_world_service =
    ros2_node.get_node_services_interface()->resolve_service_name("/world/default/" + operation);
  // True once there is any sign of a server, even if it can't be reached later
  bool server_found{false};
  // World reported by Gazebo while the number of servers was unknown
  std::string unverified_world;

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  do {
    RCLCPP_INFO(
      ros2_node.get_logger(), "Requesting list of world names. Use --world to skip this.");
    const GazeboReport report = query();
    server_found = server_found || report.answered || report.servers;

    if (report.servers.value_or(0) > 1) {
      throw error("Several Gazebo servers are running.");
    }
    if (report.worlds.size() > 1) {
      std::string problem{"Gazebo is running several worlds:"};
      for (const auto & name : report.worlds) {
        problem += " [" + name + "]";
      }
      throw error(problem + ".");
    }
    if (report.worlds.size() == 1) {
      if (report.servers) {
        RCLCPP_INFO(
          ros2_node.get_logger(), "World name was not provided. Using [%s].",
          report.worlds[0].c_str());
        return report.worlds[0];
      }
      unverified_world = report.worlds[0];
    }

    // Gazebo may still be starting or loading its worlds
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  } while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline);

  if (!rclcpp::ok()) {
    throw std::runtime_error("Interrupted while looking up the world name.");
  }
  if (!unverified_world.empty()) {
    throw error(
            "Gazebo reported the world [" + unverified_world +
            "], but it is unknown if other servers are running.");
  }
  if (server_found) {
    throw error("A Gazebo server is running, but it did not report any world.");
  }
  if (wait_for_ros_service(ros2_node, default_world_service, std::chrono::seconds(2))) {
    RCLCPP_WARN(
      ros2_node.get_logger(),
      "No Gazebo server was found. Using the world [default] because the service "
      "[%s] exists. Use --world to select another one.", default_world_service.c_str());
    return "default";
  }
  throw error("No Gazebo server was found.");
}

#endif  // WORLD_SELECTION_HPP_
