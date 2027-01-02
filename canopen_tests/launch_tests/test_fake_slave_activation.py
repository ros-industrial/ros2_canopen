#    Copyright 2026 ROS-Industrial
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

"""The fake slaves become active even if launch misses their transition events."""

import os
import unittest

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
import launch_testing
import pytest


def slave(name, node_id):
    launch_dir = os.path.join(get_package_share_directory("canopen_fake_slaves"), "launch")
    return GroupAction(
        [
            # launch listens on transition_event, so it hears nothing
            SetRemap(f"/{name}/transition_event", f"/{name}/unheard"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, f"{name}.launch.py")),
                launch_arguments={"node_name": name, "node_id": node_id}.items(),
            ),
        ]
    )


@pytest.mark.rostest
def generate_test_description():
    return (
        LaunchDescription(
            [
                slave("basic_slave", "2"),
                slave("cia402_slave", "3"),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {},
    )


class TestActivation(unittest.TestCase):
    def wait_active(self, proc_output, process):
        proc_output.assertWaitFor(
            "Reaching active state.", process=process, strict_proc_matching=False, timeout=10
        )

    def test_basic_slave(self, proc_output):
        self.wait_active(proc_output, "basic_slave_node")

    def test_cia402_slave(self, proc_output):
        self.wait_active(proc_output, "cia402_slave_node")
