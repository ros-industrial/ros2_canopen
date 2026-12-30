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

import os
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.util
import pytest

TEST_DIR = os.path.dirname(__file__)


@pytest.mark.launch_test
def generate_test_description():
    # the master entry has no driver, so init() fails before the CAN interface is opened
    container = launch_ros.actions.Node(
        package="canopen_core",
        executable="device_container_node",
        parameters=[
            {
                "bus_config": os.path.join(TEST_DIR, "bus_configs", "bad_master_no_driver.yml"),
                "master_config": os.path.join(TEST_DIR, "master.dcf"),
                "can_interface_name": "no_such_can",
            }
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                container,
                # the container exits at once; keep the launch up until the active test has run
                launch_testing.util.KeepAliveProc(),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"container": container},
    )


class TestConfigurationError(unittest.TestCase):
    def test_container_exits(self, proc_info, proc_output, container):
        proc_info.assertWaitForShutdown(process=container, timeout=20)
        proc_output.assertWaitFor(
            "Initialization failed: Fatal: Loading Master Failed.", process=container, timeout=5
        )


@launch_testing.post_shutdown_test()
class TestExitCode(unittest.TestCase):
    def test_exit_code_is_one(self, proc_info, container):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[1], process=container
        )
