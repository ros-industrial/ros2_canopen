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
import subprocess
import time

import launch_testing
import pytest
from ament_index_python import get_package_share_directory
from canopen_interfaces.msg import COData
from canopen_utils.launch_test_node import LaunchTestCase
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State

HARDWARE = "test_robot"

# CiA 402 state bits of the statusword
ENABLED = (0x27,)
# Quick stop active, or switch on disabled: the quick stop option code (0x605A) decides.
HALTED = (0x07, 0x40, 0x60)


@pytest.mark.rostest
def generate_test_description():
    share = get_package_share_directory("canopen_tests")
    launch_desc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "robot_control_setup.launch.py")
        )
    )
    return (LaunchDescription([launch_desc, launch_testing.actions.ReadyToTest()]), {})


class TestRobotSystemHeartbeatTimeout(LaunchTestCase):
    def wait_for(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return True
            time.sleep(0.1)
        return False

    def hardware_state(self):
        res = self.node.call(
            "/controller_manager/list_hardware_components",
            ListHardwareComponents,
            ListHardwareComponents.Request(),
            timeout=30.0,
        )
        # Empty until the controller_manager has loaded the robot description
        return next((c.state.id for c in res.component if c.name == HARDWARE), None)

    def activate(self):
        req = SetHardwareComponentState.Request(
            name=HARDWARE, target_state=State(id=State.PRIMARY_STATE_ACTIVE, label="active")
        )
        service = "/controller_manager/set_hardware_component_state"
        return self.node.call(service, SetHardwareComponentState, req, timeout=30.0).ok

    def assert_drive_reaches(self, joint, states):
        msg = self.node.wait_for_message(
            f"/{joint}/rpdo",
            COData,
            lambda m: m.index == 0x6041 and m.data & 0x6F in states,
            timeout=10.0,
        )
        self.assertIsNotNone(msg, f"{joint} did not reach {states}")

    def pause_first_drive(self, paused):
        # A stopped process sends no heartbeat. The master resets the drive on the timeout, so it
        # boots again once it continues.
        signal = "-STOP" if paused else "-CONT"
        subprocess.run(["pkill", signal, "-f", "cia402_slave_node.*slave_node_1"], check=paused)

    def test_one_lost_drive_halts_the_other(self, proc_output):
        active = State.PRIMARY_STATE_ACTIVE
        self.assertTrue(self.wait_for(lambda: self.hardware_state() == active, 30.0))
        self.node.wait_for_active_controllers(
            ["joint_state_broadcaster", "forward_position_controller"], timeout=60.0
        )
        self.assert_drive_reaches("joint_1", ENABLED)
        self.assert_drive_reaches("joint_2", ENABLED)

        self.pause_first_drive(True)
        try:
            inactive = State.PRIMARY_STATE_INACTIVE
            self.assertTrue(self.wait_for(lambda: self.hardware_state() == inactive, 10.0))
            self.assert_drive_reaches("joint_2", HALTED)
            self.assertFalse(self.activate())
            # Refused because of the heartbeat, not because enabling the paused drive failed
            proc_output.assertWaitFor("node(s) [2], not activating", timeout=5.0)
            self.assert_drive_reaches("joint_2", HALTED)
        finally:
            self.pause_first_drive(False)

        # RobotSystem enables its drives on activation.
        self.assertTrue(self.wait_for(self.activate, 20.0))
        self.assert_drive_reaches("joint_1", ENABLED)
        self.assert_drive_reaches("joint_2", ENABLED)
