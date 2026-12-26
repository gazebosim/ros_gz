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

import importlib.machinery
import importlib.util
import os

from launch import LaunchContext
from launch.actions import ExecuteProcess
import pytest

path = os.path.join(os.path.dirname(__file__), '..', 'launch', 'gz_sim.launch.py.in')
loader = importlib.machinery.SourceFileLoader('gz_sim_launch', path)
spec = importlib.util.spec_from_loader('gz_sim_launch', loader)
gz_sim_launch = importlib.util.module_from_spec(spec)
loader.exec_module(gz_sim_launch)


def test_shell_true_keeps_args_unsplit(monkeypatch):
    monkeypatch.setattr(gz_sim_launch.os, 'name', 'posix')
    cmd = gz_sim_launch.build_gz_cmd(
        ['ruby', '/usr/bin/gz', 'sim'], 'shapes.sdf -r', '8', True)
    assert cmd == ['ruby', '/usr/bin/gz', 'sim', 'shapes.sdf -r', '--force-version', '8']


def test_shell_true_quotes_executable_with_spaces_posix(monkeypatch):
    monkeypatch.setattr(gz_sim_launch.os, 'name', 'posix')
    cmd = gz_sim_launch.build_gz_cmd(
        ['ruby', '/opt/gz sim/bin/gz', 'sim'], 'shapes.sdf -r', '8', True)
    assert cmd == [
        'ruby', "'/opt/gz sim/bin/gz'", 'sim', 'shapes.sdf -r', '--force-version', '8'
    ]


def test_shell_true_quotes_executable_with_spaces_windows(monkeypatch):
    monkeypatch.setattr(gz_sim_launch.os, 'name', 'nt')
    cmd = gz_sim_launch.build_gz_cmd(
        ['ruby', r'C:\Program Files\Gazebo\bin\gz', 'sim'], 'shapes.sdf -r', '8', True)
    assert cmd == [
        'ruby', r'"C:\Program Files\Gazebo\bin\gz"', 'sim',
        'shapes.sdf -r', '--force-version', '8'
    ]


def test_shell_false_splits_arguments():
    cmd = gz_sim_launch.build_gz_cmd(
        ['ruby', '/usr/bin/gz', 'sim'], 'shapes.sdf -r', '8', False)
    assert cmd == ['ruby', '/usr/bin/gz', 'sim', 'shapes.sdf', '-r', '--force-version', '8']


def test_shell_false_preserves_windows_backslashes_and_spaces():
    cmd = gz_sim_launch.build_gz_cmd(
        ['ruby', r'C:\Program Files\Gazebo\bin\gz', 'sim'],
        '-s -r "my world.sdf"',
        '8',
        False,
    )
    assert cmd == [
        'ruby',
        r'C:\Program Files\Gazebo\bin\gz',
        'sim',
        '-s',
        '-r',
        'my world.sdf',
        '--force-version',
        '8',
    ]


def test_shell_false_empty_args():
    cmd = gz_sim_launch.build_gz_cmd(['ruby', '/usr/bin/gz', 'sim'], '', '8', False)
    assert cmd == ['ruby', '/usr/bin/gz', 'sim', '--force-version', '8']


@pytest.mark.parametrize('value,expected', [
    ('true', True),
    ('True', True),
    ('1', True),
    ('false', False),
    ('False', False),
    ('0', False),
])
def test_launch_argument_as_bool(value, expected):
    context = LaunchContext()
    context.launch_configurations['shell'] = value
    assert gz_sim_launch.launch_argument_as_bool(context, 'shell') is expected


@pytest.mark.parametrize('shell_value,expected_shell,expected_cmd', [
    ('false', False, ['ruby', '/usr/bin/gz', 'sim', '-s', '-r', '--force-version', '8']),
    ('False', False, ['ruby', '/usr/bin/gz', 'sim', '-s', '-r', '--force-version', '8']),
    ('0', False, ['ruby', '/usr/bin/gz', 'sim', '-s', '-r', '--force-version', '8']),
    ('true', True, ['ruby', '/usr/bin/gz', 'sim', '-s -r', '--force-version', '8']),
    ('True', True, ['ruby', '/usr/bin/gz', 'sim', '-s -r', '--force-version', '8']),
    ('1', True, ['ruby', '/usr/bin/gz', 'sim', '-s -r', '--force-version', '8']),
])
def test_launch_gz_uses_bool_shell_argument(
    monkeypatch, shell_value, expected_shell, expected_cmd
):
    monkeypatch.setattr(gz_sim_launch.GazeboRosPaths, 'get_env', staticmethod(lambda: {}))
    monkeypatch.setattr(gz_sim_launch.shutil, 'which', lambda cmd: '/usr/bin/' + cmd)

    context = LaunchContext()
    context.launch_configurations.update({
        'gz_args': '-s -r',
        'gz_version': '8',
        'ign_args': '',
        'ign_version': '',
        'debugger': 'false',
        'on_exit_shutdown': 'false',
        'shell': shell_value,
        'debug_env': 'false',
    })

    actions = gz_sim_launch.launch_gz(context)
    assert len(actions) == 1
    proc = actions[0]
    assert isinstance(proc, ExecuteProcess)
    assert proc.shell is expected_shell
    assert [part[0].text for part in proc.cmd] == expected_cmd
