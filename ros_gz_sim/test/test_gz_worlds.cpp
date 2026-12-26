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

#include <gz/msgs/stringmsg_v.pb.h>

#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include <gz/transport/Node.hh>

// Simple application that reports the worlds given as arguments, as a Gazebo
// server does. This works in conjunction with test_entity_tools_world.launch.py
int main(int argc, char ** argv)
{
  std::vector<std::string> worlds;
  // Ignore the ROS arguments added by launch
  for (int i = 1; i < argc && std::string(argv[i]) != "--ros-args"; ++i) {
    worlds.push_back(argv[i]);
  }

  gz::transport::Node node;
  std::function<bool(gz::msgs::StringMsg_V &)> cb =
    [&worlds](gz::msgs::StringMsg_V & res) -> bool {
      for (const auto & world : worlds) {
        res.add_data(world);
      }
      return true;
    };
  if (!node.Advertise("/gazebo/worlds", cb)) {
    return 1;
  }
  // The test waits for this line
  std::cout << "Reporting worlds" << std::endl;
  gz::transport::waitForShutdown();
  return 0;
}
