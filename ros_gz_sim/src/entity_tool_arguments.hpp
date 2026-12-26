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

#ifndef ENTITY_TOOL_ARGUMENTS_HPP_
#define ENTITY_TOOL_ARGUMENTS_HPP_

#include <string>
#include <vector>

#include <CLI/CLI.hpp>
#include <rclcpp/rclcpp.hpp>

/// \brief Add the `--world` option shared by the entity tools.
/// \param[in] app Application to add the option to.
/// \param[out] world_name Set to the requested world, untouched if there is none.
inline void add_world_option(CLI::App & app, std::string & world_name)
{
  app.add_option(
    "--world", world_name,
    "Name of the world. If omitted, Gazebo is asked for the world it is running");
}

/// \brief Parse the command line without its ROS arguments.
///
/// `rclcpp::init()` reads the ROS arguments (`--ros-args ...`, which launch
/// always adds) but leaves them in argv, where CLI11 would reject them.
/// \param[in] app Application that parses the arguments.
/// \param[in] argc Argument count.
/// \param[in] argv Argument vector.
/// \throws CLI::ParseError if the remaining arguments are invalid.
inline void parse_non_ros_arguments(CLI::App & app, int argc, const char * const * argv)
{
  const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<const char *> arg_pointers;
  for (const auto & arg : args) {
    arg_pointers.push_back(arg.c_str());
  }
  app.parse(static_cast<int>(arg_pointers.size()), arg_pointers.data());
}

#endif  // ENTITY_TOOL_ARGUMENTS_HPP_
