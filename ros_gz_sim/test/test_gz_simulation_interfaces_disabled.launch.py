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

from pathlib import Path
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
import rclpy
from rosgraph_msgs.msg import Clock
import simulation_interfaces.srv as si

GZ_SERVER_NODE_NAME = 'gz_server'


def generate_test_description():
    test_dir = Path(__file__).parent
    test_sdf_file = str(test_dir / 'sdf' / 'gz_simulation_interfaces.sdf')

    server_node = Node(
        package='ros_gz_sim',
        executable='gzserver',
        name=GZ_SERVER_NODE_NAME,
        output='screen',
        parameters=[{'world_sdf_file': test_sdf_file,
                     'simulation_interfaces': False}],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )

    return (
        LaunchDescription(
            [
                SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1'),
                server_node,
                clock_bridge,
                ReadyToTest(),
            ]
        ),
        locals(),
    )


class TestGzSimulationInterfacesDisabled(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        self.node = rclpy.create_node('test_interfaces_disabled')

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_server_runs_without_the_interfaces(self):
        # The simulation runs: its clock comes through the bridge.
        clocks = []
        self.node.create_subscription(Clock, '/clock', clocks.append, 10)
        end = time.monotonic() + 30
        while not clocks and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.5)
        self.assertTrue(clocks, 'no clock from the simulation')

        # And the simulation interfaces are not offered.
        client = self.node.create_client(
            si.GetSimulationState,
            f'{GZ_SERVER_NODE_NAME}/get_simulation_state')
        self.assertFalse(client.wait_for_service(timeout_sec=5))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        # The bridge stops with SIGINT, and may report it.
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15])
