// Copyright 2025 Open Source Robotics Foundation, Inc.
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

#include "set_entity_state.hpp"

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/serialized_map.pb.h>
#include <gz/msgs/world_control_state.pb.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_set>

#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>

#include "../gazebo_proxy.hpp"
#include "../utils.hpp"
#include "simulation_interfaces/srv/set_entity_state.hpp"

namespace ros_gz_sim
{
namespace gz_simulation_interfaces
{
namespace services
{
using SetEntityStateSrv = simulation_interfaces::srv::SetEntityState;
using RequestPtr = SetEntityStateSrv::Request::ConstSharedPtr;
using ResponsePtr = SetEntityStateSrv::Response::SharedPtr;

using simulation_interfaces::msg::Result;
namespace components = gz::sim::components;

SetEntityState::SetEntityState(
  std::shared_ptr<rclcpp::Node> ros_node, std::shared_ptr<GazeboProxy> gz_proxy)
: HandlerBase(ros_node, gz_proxy)
{
  const auto control_state_service = this->gz_proxy_->PrefixTopic("control/state");
  if (!this->gz_proxy_->WaitForGzService(control_state_service)) {
    RCLCPP_ERROR_STREAM(
      this->ros_node_->get_logger(),
      "Gazebo service [" << control_state_service << "] is not available. "
                         << "The [SetEntityState] interface will not function properly.");
  }
  auto service_cb = [this, control_state_service](RequestPtr request, ResponsePtr response) {
      if (!this->gz_proxy_->AssertUpdatedState(response->result)) {
        return;
      }

      if (!request->set_pose && !request->set_twist && !request->set_acceleration) {
        RCLCPP_WARN_ONCE(
          this->ros_node_->get_logger(),
          "SetEntityState request ignored because all set_* flags are false");
      }

      const auto & position = request->state.pose.position;
      const auto & orientation = request->state.pose.orientation;
      const auto orientation_norm_squared =
        orientation.x * orientation.x + orientation.y * orientation.y +
        orientation.z * orientation.z + orientation.w * orientation.w;
      if (
        request->set_pose &&
        (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z) || !std::isfinite(orientation_norm_squared) ||
        orientation_norm_squared <= std::numeric_limits<double>::epsilon()))
      {
        response->result.result = SetEntityStateSrv::Response::INVALID_POSE;
        response->result.error_message = "Pose must have a finite position and valid orientation";
        return;
      }

      gz::msgs::WorldControlState control_msg;
      bool entity_found = false;
      bool frame_found = true;
      bool frame_ambiguous = false;
      bool invalid_static_state = false;

      this->gz_proxy_->WithEcm(
        [&](gz::sim::EntityComponentManager & ecm) {
          const auto entity = ecm.EntityByName(request->entity);
          if (!entity) {
            return;
          }
          entity_found = true;

          gz::math::Pose3d frame_world_pose = gz::math::Pose3d::Zero;
          gz::math::Vector3d frame_linear_vel = gz::math::Vector3d::Zero;
          gz::math::Vector3d frame_angular_vel = gz::math::Vector3d::Zero;
          const auto & frame_id = request->state.header.frame_id;
          // Note: if frame_id refers to the target entity itself, the requested pose
          // is composed with its current world pose, so repeating the request moves it again.
          if (!frame_id.empty() && frame_id != "world") {
            const auto frame_entities = gz::sim::entitiesFromScopedName(frame_id, ecm);
            if (frame_entities.empty()) {
              frame_found = false;
              return;
            }
            if (frame_entities.size() > 1) {
              frame_ambiguous = true;
              return;
            }
            const auto frame_entity = *frame_entities.begin();
            frame_world_pose = gz::sim::worldPose(frame_entity, ecm);

            gz::sim::Link frame_link(frame_entity);
            gz::sim::Model frame_model(frame_entity);
            if (frame_link.Valid(ecm)) {
              frame_linear_vel =
              frame_link.WorldLinearVelocity(ecm).value_or(gz::math::Vector3d::Zero);
              frame_angular_vel =
              frame_link.WorldAngularVelocity(ecm).value_or(gz::math::Vector3d::Zero);
            } else if (frame_model.Valid(ecm) && !frame_model.Static(ecm)) {
              const auto canonical_link_entity = frame_model.CanonicalLink(ecm);
              if (canonical_link_entity != gz::sim::kNullEntity) {
                gz::sim::Link canonical_link(canonical_link_entity);
                const auto * canonical_pose = ecm.Component<components::Pose>(
                  canonical_link_entity);
                const auto X_LM_pos = canonical_pose ?
                canonical_pose->Data().Inverse().Pos() : gz::math::Vector3d::Zero;
                frame_linear_vel =
                canonical_link.WorldLinearVelocity(ecm, X_LM_pos).value_or(
                  gz::math::Vector3d::Zero);
                frame_angular_vel =
                canonical_link.WorldAngularVelocity(ecm).value_or(gz::math::Vector3d::Zero);
              }
            }
          }

          gz::sim::Model model(*entity);
          const auto nonzero = [](const auto & vector) {
            return vector.x != 0.0 || vector.y != 0.0 || vector.z != 0.0;
          };
          if (
            model.Static(ecm) &&
            ((request->set_twist &&
            (nonzero(request->state.twist.linear) || nonzero(request->state.twist.angular))) ||
            (request->set_acceleration &&
            (nonzero(request->state.acceleration.linear) ||
            nonzero(request->state.acceleration.angular)))))
          {
            invalid_static_state = true;
            return;
          }

          std::unordered_set<gz::sim::ComponentTypeId> component_types;
          gz::math::Pose3d target_world_pose = gz::math::Pose3d::Zero;
          if (request->set_pose) {
            auto pose = ConvertPose(request->state.pose);
            pose.Rot().Normalize();
            pose = frame_world_pose * pose;
            target_world_pose = pose;
            model.SetWorldPoseCmd(ecm, pose);
            component_types.insert(components::WorldPoseCmd::typeId);
          }

          if (request->set_twist && !model.Static(ecm)) {
            // Velocity command components are consumed before the pose command updates the
            // entity pose, so convert the requested world-frame twist using the current pose.
            const auto entity_world_pose = gz::sim::worldPose(*entity, ecm);
            const auto lever_arm =
            (request->set_pose ? target_world_pose.Pos() : entity_world_pose.Pos()) -
            frame_world_pose.Pos();
            const auto world_linear_vel =
            frame_linear_vel + frame_angular_vel.Cross(lever_arm) +
            frame_world_pose.Rot().RotateVector(ConvertVector3(request->state.twist.linear));
            const auto world_angular_vel =
            frame_angular_vel +
            frame_world_pose.Rot().RotateVector(ConvertVector3(request->state.twist.angular));

            const auto linear_vel_cmd_body = entity_world_pose.Rot().RotateVectorReverse(
              world_linear_vel);
            const auto angular_vel_cmd_body = entity_world_pose.Rot().RotateVectorReverse(
              world_angular_vel);

            ecm.SetComponentData<components::LinearVelocityCmd>(*entity, linear_vel_cmd_body);
            ecm.SetComponentData<components::AngularVelocityCmd>(*entity, angular_vel_cmd_body);
            component_types.insert(components::LinearVelocityCmd::typeId);
            component_types.insert(components::AngularVelocityCmd::typeId);
          }

          if (component_types.empty()) {
            return;
          }
          control_msg.mutable_state()->CopyFrom(ecm.State(
            {*entity}, component_types));
        });

      if (!entity_found) {
        response->result.result = Result::RESULT_NOT_FOUND;
        response->result.error_message = "Requested entity was not found";
        return;
      }
      if (!frame_found) {
        response->result.result = Result::RESULT_NOT_FOUND;
        response->result.error_message = "Requested reference frame entity was not found";
        return;
      }
      if (frame_ambiguous) {
        response->result.result = Result::RESULT_OPERATION_FAILED;
        response->result.error_message =
          "Reference frame name is ambiguous; please use a scoped name";
        return;
      }
      if (invalid_static_state) {
        response->result.result = Result::RESULT_OPERATION_FAILED;
        response->result.error_message =
          "Cannot set non-zero twist or acceleration on static entity";
        return;
      }
      if (!request->set_pose && !request->set_twist) {
        response->result.result = Result::RESULT_OK;
        return;
      }

      control_msg.mutable_world_control()->set_pause(this->gz_proxy_->Paused());
      bool result;
      gz::msgs::Boolean reply;
      const bool executed = this->gz_proxy_->GzNode()->Request(
        control_state_service, control_msg, GazeboProxy::kGzServiceTimeoutMs, reply, result);
      if (!executed) {
        response->result.result = Result::RESULT_OPERATION_FAILED;
        response->result.error_message = "Timed out while trying to set entity state";
      } else if (result && reply.data()) {
        response->result.result = Result::RESULT_OK;
      } else {
        response->result.result = Result::RESULT_OPERATION_FAILED;
        response->result.error_message = "Gazebo failed to set entity state";
      }
    };
  this->services_handle_ =
    ros_node->create_service<SetEntityStateSrv>("set_entity_state", service_cb);

  RCLCPP_INFO_STREAM(
    ros_node->get_logger(), "Created service " << this->services_handle_->get_service_name());
}
}  // namespace services
}  // namespace gz_simulation_interfaces
}  // namespace ros_gz_sim
