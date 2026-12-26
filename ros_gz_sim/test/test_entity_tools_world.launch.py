# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import contextlib
import os
import threading
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable

from launch_ros.actions import Node

import launch_testing
from launch_testing.tools import launch_process

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from ros_gz_interfaces.srv import DeleteEntity, SetEntityPose, SpawnEntity

# World reported by Gazebo. The names are unique, so that other tests or bridges
# can't offer or call the same services.
DISCOVERED_WORLD = f'shapes_{os.getpid()}'
# World given with --world, not reported by Gazebo
EXPLICIT_WORLD = f'other_{os.getpid()}'
# Services of this "world" are only reachable by remapping
REMAPPED_WORLD = f'remapped_{os.getpid()}'

SERVICES = {'create': SpawnEntity, 'remove': DeleteEntity, 'set_pose': SetEntityPose}

# Operation, node name and arguments of every tool
TOOLS = {
    'spawn_entity': (
        'create', 'entity_spawner',
        ['--name', 'box', '--sdf_filename', 'box.sdf', '--pos', '1', '-2', '3']),
    'delete_entity': (
        'remove', 'entity_deleter',
        ['--name', 'box']),
    'set_entity_pose': (
        'set_pose', 'entity_pose_setter',
        ['--id', '8', '--pos', '1', '-2', '3', '--quat', '0', '0', '1', '0']),
}


# The tools are launched by the tests, one at a time and once the services are
# available: a ROS service may lose the request or the response of a client that
# it hasn't discovered yet, which is likely if many processes start together.
def generate_test_description():
    gazebo = Node(package='ros_gz_sim', executable='test_gz_worlds',
                  arguments=[DISCOVERED_WORLD], output='screen')
    return LaunchDescription([
        SetEnvironmentVariable('GZ_PARTITION', f'test_entity_tools_world_{os.getpid()}'),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        gazebo,
        launch_testing.actions.ReadyToTest(),
    ]), {'gazebo': gazebo}


class EntityToolsWorldTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # Names of the services called and their requests
        cls.requests = []

        rclpy.init()
        cls.addClassCleanup(rclpy.shutdown)
        node = rclpy.create_node('fake_bridge')
        cls.addClassCleanup(node.destroy_node)
        # The tools must not use the services of the world `default`
        services = {
            f'/world/{world}/{operation}': srv_type
            for world in ['default', DISCOVERED_WORLD, EXPLICIT_WORLD, REMAPPED_WORLD]
            for operation, srv_type in SERVICES.items()}
        for name, srv_type in services.items():
            cls.offer_service(node, srv_type, name)

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        cls.addClassCleanup(thread.join)
        cls.addClassCleanup(executor.shutdown)

        cls.wait_for_services(services)

    @classmethod
    def offer_service(cls, node, srv_type, name):
        def callback(request, response):
            cls.requests.append((name, request))
            response.success = True
            return response
        node.create_service(srv_type, name, callback)

    # Waits until another participant, as the tools are, discovers the services
    @staticmethod
    def wait_for_services(services):
        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node('service_probe', context=context)
        try:
            for name, srv_type in services.items():
                client = node.create_client(srv_type, name)
                assert client.wait_for_service(timeout_sec=30), f'{name} is not available'
        finally:
            node.destroy_node()
            rclpy.shutdown(context=context)

    def test_discovered_world(self, gazebo, launch_service, proc_info, proc_output):
        self.wait_for_gazebo(gazebo, proc_output)
        for tool in TOOLS:
            process = self.run_tool(
                tool, DISCOVERED_WORLD, launch_service, proc_info, proc_output)
            self.assertIn(f'Using [{DISCOVERED_WORLD}]', process.output)

    def test_explicit_world(self, gazebo, launch_service, proc_info, proc_output):
        # Gazebo reports another world, which must not matter
        self.wait_for_gazebo(gazebo, proc_output)
        for tool in TOOLS:
            self.run_tool(
                tool, EXPLICIT_WORLD, launch_service, proc_info, proc_output,
                arguments=['--world', EXPLICIT_WORLD])

    def test_remappings(self, launch_service, proc_info, proc_output):
        for tool, (operation, node_name, _) in TOOLS.items():
            # Rules for all nodes, for the node of the tool and for its new name
            for name, rule_prefix in [
                ('renamed_tool', ''), (None, f'{node_name}:'), ('renamed_tool', 'renamed_tool:')
            ]:
                process = self.run_tool(
                    tool, REMAPPED_WORLD, launch_service, proc_info, proc_output,
                    arguments=['--world', EXPLICIT_WORLD], name=name,
                    remappings=[(f'{rule_prefix}/world/{EXPLICIT_WORLD}/{operation}',
                                 f'/world/{REMAPPED_WORLD}/{operation}')])
                self.assertIn(f'[{name or node_name}]', process.output)

    # Without Gazebo, the tools use the world `default` if its service exists. A rule
    # for the node of the tool must apply to that check and to the request, although
    # the original service exists as well.
    def test_remapped_fallback(self, launch_service, proc_info, proc_output):
        self.requests.clear()
        processes = {}
        exited = {}
        with contextlib.ExitStack() as stack:
            # All tools wait for Gazebo at once, but send their requests one by one
            for tool, (operation, node_name, _) in TOOLS.items():
                action = self.tool_action(
                    tool, additional_env={'GZ_PARTITION': f'no_gazebo_{os.getpid()}'},
                    remappings=[(f'{node_name}:/world/default/{operation}',
                                 f'/world/{REMAPPED_WORLD}/{operation}')])
                processes[tool] = stack.enter_context(
                    launch_process(launch_service, action, proc_info, proc_output))
                time.sleep(1)
            for tool, process in processes.items():
                exited[tool] = process.wait_for_shutdown(timeout=90)

        for tool, process in processes.items():
            operation = TOOLS[tool][0]
            self.check_exit(tool, process, exited[tool])
            self.assertIn(
                f'the service [/world/{REMAPPED_WORLD}/{operation}] exists', process.output)
        self.assertEqual(
            sorted(name for name, _ in self.requests),
            sorted(f'/world/{REMAPPED_WORLD}/{operation}' for operation in SERVICES))

    def wait_for_gazebo(self, gazebo, proc_output):
        proc_output.assertWaitFor(
            'Reporting worlds', process=gazebo, stream='stdout', timeout=30)

    # Runs a tool until it exits and checks that its only request was sent to the
    # expected world. launch adds `--ros-args` to the arguments, so this also
    # checks that the tools accept them.
    def run_tool(self, tool, expected_world, launch_service, proc_info, proc_output,
                 arguments=(), **kwargs):
        operation = TOOLS[tool][0]
        self.requests.clear()
        action = self.tool_action(tool, arguments, **kwargs)
        with launch_process(launch_service, action, proc_info, proc_output) as process:
            exited = process.wait_for_shutdown(timeout=60)
        self.check_exit(tool, process, exited)

        self.assertEqual(
            [name for name, _ in self.requests], [f'/world/{expected_world}/{operation}'])
        getattr(self, f'check_{operation}')(self.requests[0][1])
        return process

    def tool_action(self, tool, arguments=(), **kwargs):
        return Node(
            package='ros_gz_sim', executable=tool, arguments=[*TOOLS[tool][2], *arguments],
            parameters=[{'use_sim_time': False}], output='screen', **kwargs)

    def check_exit(self, tool, process, exited):
        if not exited:
            # launch_process() interrupts the tool but doesn't wait for it
            process.wait_for_shutdown(timeout=15)
        received = [name for name, _ in self.requests]
        self.assertTrue(exited, f'{tool} did not exit. Requests received: {received}')
        self.assertEqual(process.exit_code, launch_testing.asserts.EXIT_OK, f'{tool} failed')

    def check_create(self, request):
        factory = request.entity_factory
        self.assertEqual((factory.name, factory.sdf_filename), ('box', 'box.sdf'))
        self.check_pose(factory.pose, (0.0, 0.0, 0.0, 1.0))

    def check_remove(self, request):
        entity = request.entity
        self.assertEqual((entity.name, entity.id, entity.type), ('box', 0, entity.MODEL))

    def check_set_pose(self, request):
        entity = request.entity
        self.assertEqual((entity.name, entity.id, entity.type), ('', 8, entity.MODEL))
        self.check_pose(request.pose, (0.0, 0.0, 1.0, 0.0))

    def check_pose(self, pose, orientation):
        self.assertEqual((pose.position.x, pose.position.y, pose.position.z), (1.0, -2.0, 3.0))
        self.assertEqual(
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            orientation)


@launch_testing.post_shutdown_test()
class ProcessesTest(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
