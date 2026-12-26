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

"""cia402 fake slave in cyclic synchronous position mode, through the 402 driver.

Positions are compared in device units; the driver scales targets by 1000, so
target 0.1234 is 123 device units.
"""

import os
import threading
import time
import unittest

from ament_index_python import get_package_share_directory
from canopen_interfaces.srv import COTargetDouble, CORead, COWrite
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

DEVICE = "/test1/cia402_device_1/"
POSITION_LIMITS = 0x607D


@pytest.mark.rostest
def generate_test_description():
    setup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("canopen_tests"), "launch", "cia402_setup.launch.py"
            )
        )
    )
    return LaunchDescription([setup, launch_testing.actions.ReadyToTest()]), {}


class Device:
    """The 402 driver's services; positions in device units from its joint_states."""

    def __init__(self, node):
        self.node = node
        self.joint_state = None
        node.create_subscription(JointState, DEVICE + "joint_states", self.on_joint_state, 10)

    def on_joint_state(self, msg):
        self.joint_state = msg

    def call(self, name, srv_type, request, timeout=5.0, attempts=2):
        client = self.node.create_client(srv_type, DEVICE + name)
        assert client.wait_for_service(timeout_sec=30.0), f"{name} not available"
        try:
            for _ in range(attempts):
                future = client.call_async(request)
                deadline = time.monotonic() + timeout
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.01)
                if future.done():
                    return future.result()
            raise AssertionError(f"{name} timed out")
        finally:
            self.node.destroy_client(client)

    def wait_ready(self, timeout=30.0):
        # the driver answers SDO requests only once the slave has booted; position() also
        # needs its first joint_states message
        deadline = time.monotonic() + timeout
        request = CORead.Request(index=0x6041, subindex=0)
        while True:
            try:
                if (
                    self.call("sdo_read", CORead, request, timeout=2.0, attempts=1).success
                    and self.joint_state is not None
                ):
                    return
            except AssertionError:  # an SDO request during boot can time out
                pass
            assert time.monotonic() < deadline, "driver not active"
            time.sleep(0.5)

    def trigger(self, name):
        assert self.call(name, Trigger, Trigger.Request()).success, f"{name} failed"

    def target(self, value):
        assert self.call("target", COTargetDouble, COTargetDouble.Request(target=value)).success

    def sdo_write(self, index, subindex, value):
        request = COWrite.Request(index=index, subindex=subindex, data=value & 0xFFFFFFFF)
        assert self.call("sdo_write", COWrite, request).success

    def position(self):
        # the driver scales device units by 0.001
        return round(self.joint_state.position[0] * 1000.0)

    def wait_position(self, expected, timeout=5.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.position()
            if last == expected:
                return
            time.sleep(0.02)
        raise AssertionError(f"position {last} != {expected} after {timeout} s")


class TestCyclicSynchronousPosition(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("test_fake_cia402_csp")
        cls.ok = True
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()
        cls.dev = Device(cls.node)
        cls.dev.wait_ready()

    @classmethod
    def spin(cls):
        while cls.ok:
            rclpy.spin_once(cls.node, timeout_sec=0.05)

    @classmethod
    def tearDownClass(cls):
        cls.ok = False
        cls.thread.join()
        cls.node.destroy_node()
        rclpy.shutdown()

    def enter_csp(self):
        self.dev.trigger("position_mode")
        self.dev.trigger("cyclic_position_mode")

    def test_1_moves_without_limits(self):
        # 0/0 disables the software limits (continuous axis); limits are read on mode entry
        self.dev.sdo_write(POSITION_LIMITS, 1, 0)
        self.dev.sdo_write(POSITION_LIMITS, 2, 0)
        self.dev.trigger("init")
        self.enter_csp()
        self.dev.target(2.5)
        self.dev.wait_position(2500)

    def test_2_resolves_single_device_units(self):
        self.dev.target(0.1234)
        self.dev.wait_position(123)
        # the driver truncates the scaled target: -2.5 -> -2
        self.dev.target(-0.0025)
        self.dev.wait_position(-2)

    def test_3_follows_again_after_reenable(self):
        self.dev.trigger("disable")
        self.dev.trigger("enable")
        self.dev.target(0.5)
        self.dev.wait_position(500)

    def test_4_clamps_to_the_software_limits(self):
        self.dev.sdo_write(POSITION_LIMITS, 1, -1000)
        self.dev.sdo_write(POSITION_LIMITS, 2, 1000)
        self.enter_csp()
        self.dev.target(3.0)
        self.dev.wait_position(1000)
        # an unclamped move passes 1000 on its way to 3000: it must stay there
        time.sleep(0.5)
        self.assertEqual(self.dev.position(), 1000)
