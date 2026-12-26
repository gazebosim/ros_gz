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

#ifndef ENTITY_TOOL_NODE_NAMES_HPP_
#define ENTITY_TOOL_NODE_NAMES_HPP_

// Names of the nodes of the entity tools, before remapping. The world selection
// must use the same name as the node of the tool, so that remapping rules limited
// to that node apply to both.
constexpr char kEntitySpawnerNodeName[] = "entity_spawner";
constexpr char kEntityDeleterNodeName[] = "entity_deleter";
constexpr char kEntityPoseSetterNodeName[] = "entity_pose_setter";

#endif  // ENTITY_TOOL_NODE_NAMES_HPP_
