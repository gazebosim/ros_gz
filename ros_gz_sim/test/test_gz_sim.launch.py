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

import os
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts


def generate_test_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': '-s -r -v 3 empty.sdf',
            'shell': 'false',
        }.items(),
    )

    return (
        LaunchDescription([
            SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1'),
            gz_sim,
            launch_testing.actions.ReadyToTest(),
        ]),
        locals(),
    )


class TestGzSimLaunch(unittest.TestCase):

    def test_gazebo_starts(self, proc_output):
        proc_output.assertWaitFor(
            'Serving world names on [/gazebo/worlds]',
            process='gazebo',
            stream='stdout',
            timeout=30,
        )


@launch_testing.post_shutdown_test()
class TestGzSimShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
