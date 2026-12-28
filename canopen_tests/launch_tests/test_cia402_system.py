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

"""Cia402System against a fake CiA 402 slave, driven through ros2_control controllers."""

import math
import os
import socket
import struct

import launch
import launch_testing
import pytest
from ament_index_python import get_package_share_directory
from canopen_interfaces.msg import COData
from canopen_utils.launch_test_node import LaunchTestCase
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

JOINT = "node_1"
CONTROLLER = "/cia402_device_1_controller"
EMCY_COB_ID = 0x82  # EMCY of the slave's node ID 2


@pytest.mark.rostest
def generate_test_description():
    launch_desc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("canopen_tests"), "launch", "cia402_system.launch.py"
            )
        )
    )
    config = os.path.join(
        get_package_share_directory("canopen_tests"),
        "config",
        "cia402_system",
        "ros2_controllers.yaml",
    )
    emcy_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["emcy_broadcaster", "--param-file", config],
    )
    ready_to_test = launch.actions.TimerAction(
        period=5.0, actions=[launch_testing.actions.ReadyToTest()]
    )
    return LaunchDescription([launch_desc, emcy_spawner, ready_to_test]), {}


# test methods run in name order and build on each other
class TestCia402System(LaunchTestCase):

    def trigger(self, service):
        response = self.node.call(f"{CONTROLLER}/{service}", Trigger, Trigger.Request(), 10.0)
        self.assertTrue(response.success, f"{service} failed: {response.message}")

    def move_to(self, target):
        publisher = self.node.create_publisher(
            Float64MultiArray, "/forward_position_controller/commands", 10
        )
        try:
            position = self.node.joint_position(
                JOINT,
                timeout=20.0,
                predicate=lambda p: abs(p - target) < 0.01,
                on_tick=lambda: publisher.publish(Float64MultiArray(data=[target])),
            )
        finally:
            self.node.destroy_publisher(publisher)
        self.assertIsNotNone(position, f"{JOINT} did not reach {target}")

    def send_emcy(self, frame, expected):
        """Send frame as EMCY from the slave until JOINT's emcy/* states show expected.

        expected is [error_code, error_register, manufacturer_error_code5], which the
        emcy_broadcaster publishes as position, velocity and effort.
        """

        def matches(msg):
            return [msg.position[0], msg.velocity[0], msg.effort[0]] == expected

        with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
            can.bind(("vcan0",))
            msg = self.node.wait_for_message(
                "/emcy_broadcaster/joint_states",
                JointState,
                matches,
                timeout=10.0,
                on_tick=lambda: can.send(struct.pack("=IB3x8s", EMCY_COB_ID, 8, frame)),
            )
        self.assertIsNotNone(msg, f"EMCY state interfaces never showed {expected}")

    def test_1_controllers_active(self):
        self.node.wait_for_active_controllers(
            [
                "joint_state_broadcaster",
                "cia402_device_1_controller",
                "forward_position_controller",
            ]
        )

    def test_2_states_published(self):
        position = self.node.joint_position(JOINT, predicate=math.isfinite)
        self.assertIsNotNone(position, "no finite position state published")

    def test_2_rpdo_published(self):
        # rpdo/* keeps the last object received per cycle, any of the slave's TPDO objects
        msg = self.node.wait_for_message(
            f"{CONTROLLER}/rpdo",
            COData,
            lambda m: m.index in (0x6041, 0x6061, 0x6064, 0x606C),
            timeout=2.0,
        )
        self.assertIsNotNone(msg, "no received PDO object published on rpdo")

    def test_3_init(self):
        self.trigger("init")

    def test_4_position_mode(self):
        self.trigger("position_mode")

    def test_5_position_command_moves_motor(self):
        self.move_to(1.0)
        self.move_to(-0.5)

    def test_6_halt_and_recover(self):
        self.trigger("halt")
        self.trigger("recover")

    def test_7_emcy(self):
        # error code 0x8611, error register 0x81, manufacturer-specific bytes 1 to 5
        self.send_emcy(
            bytes([0x11, 0x86, 0x81, 1, 2, 3, 4, 5]),
            [0x8611, 0x81, 5],
        )
        # error reset
        self.send_emcy(bytes(8), [0, 0, 0])

    def test_8_nmt_start_node(self):
        # At the end: without the feedback the service never answers and blocks its controller.
        self.trigger("nmt_start_node")

    def test_9_nmt_reset_node(self):
        # Very last: the slave reboots.
        self.trigger("nmt_reset_node")
