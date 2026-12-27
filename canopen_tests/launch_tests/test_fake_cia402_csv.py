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

"""cia402 fake slave in cyclic synchronous velocity mode, through the 402 driver.

Positions and velocities are compared in device units; the driver scales targets
by 1000, so target 0.05 is 50 device units per second.
"""

import os
import threading
import time
import unittest

from ament_index_python import get_package_share_directory
from canopen_interfaces.srv import COTargetDouble, CORead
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
    """The 402 driver's services; positions and velocities in device units from joint_states."""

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

    def position(self):
        # the driver scales device units by 0.001
        return round(self.joint_state.position[0] * 1000.0)

    def velocity(self):
        return round(self.joint_state.velocity[0] * 1000.0)

    def travel(self, seconds):
        start = self.position()
        time.sleep(seconds)
        return self.position() - start


class TestCyclicSynchronousVelocity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("test_fake_cia402_csv")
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

    def test_1_integrates_the_target_velocity(self):
        self.dev.trigger("init")
        self.dev.trigger("cyclic_velocity_mode")
        self.dev.target(0.05)
        time.sleep(0.5)
        self.assertEqual(self.dev.velocity(), 50)
        # 50 units/s over 2 s; slack for thread timing
        self.assertAlmostEqual(self.dev.travel(2.0), 100, delta=15)

    def test_2_small_velocities_still_move(self):
        # 5 units/s is below one unit per 10 ms cycle
        self.dev.target(-0.005)
        time.sleep(0.5)
        self.assertAlmostEqual(self.dev.travel(4.0), -20, delta=4)

    def test_3_zero_velocity_stands_still(self):
        self.dev.target(0.0)
        time.sleep(0.5)
        self.assertEqual(self.dev.velocity(), 0)
        self.assertEqual(self.dev.travel(1.0), 0)

    def test_4_moves_again_after_halt_and_recover(self):
        # halt is a quick stop: the mode loop exits and must restart on recover
        self.dev.trigger("halt")
        time.sleep(0.5)
        self.dev.trigger("recover")
        self.dev.target(0.05)
        time.sleep(0.5)
        self.assertAlmostEqual(self.dev.travel(1.0), 50, delta=10)

    def test_5_position_saturates_at_the_int32_limit(self):
        # 2e9 units/s passes INT32_MAX within about a second; the position must not wrap
        self.dev.target(2000000.0)
        time.sleep(2.0)
        self.assertEqual(self.dev.position(), 2147483647)

    def test_6_reversing_moves_away_from_the_limit_at_once(self):
        # the integrated position stops at the limit, so it does not have to wind back first
        self.dev.target(-0.05)
        time.sleep(0.5)
        self.assertAlmostEqual(self.dev.travel(1.0), -50, delta=10)
