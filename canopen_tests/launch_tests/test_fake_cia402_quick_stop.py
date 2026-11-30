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

"""cia402 fake slave quick stop: it stops a move, the option code (0x605A) decides the end state.

The statusword (0x6041) is read from the slave's object dictionary.
"""

import os
import threading
import time
import unittest

from ament_index_python import get_package_share_directory
from canopen_interfaces.srv import CORead, COTargetDouble, COWrite
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import pytest
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

DEVICE = "/test1/cia402_device_1/"
STATUSWORD = 0x6041
ACTUAL_POSITION = 0x6064
ACTUAL_VELOCITY = 0x606C
QUICK_STOP_OPTION_CODE = 0x605A
# CiA 402 states as (statusword mask, value)
OPERATION_ENABLED = (0x6F, 0x27)
SWITCH_ON_DISABLED = (0x4F, 0x40)
QUICK_STOP_AT_STANDSTILL = (0x46F, 0x407)  # quick stop active, target reached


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


class TestQuickStop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("test_fake_cia402_quick_stop")
        cls.ok = True
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()
        # the driver answers SDO requests only once the slave has booted
        deadline = time.monotonic() + 30.0
        while True:
            try:
                if cls.statusword() is not None:
                    break
            except AssertionError:  # an SDO request during boot can time out
                pass
            assert time.monotonic() < deadline, "driver not active"
            time.sleep(0.5)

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

    @classmethod
    def call(cls, name, srv_type, request, timeout=5.0, attempts=2):
        client = cls.node.create_client(srv_type, name)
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
            cls.node.destroy_client(client)

    def trigger(self, name):
        return self.call(name, Trigger, Trigger.Request()).success

    @classmethod
    def read(cls, index):
        res = cls.call(DEVICE + "sdo_read", CORead, CORead.Request(index=index, subindex=0))
        return res.data if res.success else None

    @classmethod
    def statusword(cls):
        return cls.read(STATUSWORD)

    def position(self):
        for _ in range(5):  # an SDO read can time out now and then
            value = self.read(ACTUAL_POSITION)
            if value is not None:
                return value
            time.sleep(0.1)
        raise AssertionError("actual position not readable")

    def wait_state(self, expected, timeout=5.0):
        mask, value = expected
        deadline = time.monotonic() + timeout
        word = None
        while time.monotonic() < deadline:
            word = self.statusword()
            if word is not None and word & mask == value:
                return
            time.sleep(0.05)
        raise AssertionError(f"statusword {word} is not {value:#x} under mask {mask:#x}")

    def test_1_option_code_2_switches_the_voltage_off_after_stopping(self):
        # the test EDS sets 0x605A to 2: quick stop ramp, then Switch On Disabled
        self.assertTrue(self.trigger(DEVICE + "init"))
        self.wait_state(OPERATION_ENABLED)
        self.assertTrue(self.trigger(DEVICE + "halt"))
        self.wait_state(SWITCH_ON_DISABLED)

    def test_2_option_code_5_stays_in_quick_stop_at_standstill(self):
        request = COWrite.Request(index=QUICK_STOP_OPTION_CODE, subindex=0, data=5)
        self.assertTrue(self.call(DEVICE + "sdo_write", COWrite, request).success)
        self.assertTrue(self.trigger(DEVICE + "recover"))
        self.wait_state(OPERATION_ENABLED)
        self.assertTrue(self.trigger(DEVICE + "halt"))
        self.wait_state(QUICK_STOP_AT_STANDSTILL)
        time.sleep(1.0)
        self.wait_state(QUICK_STOP_AT_STANDSTILL, timeout=0.5)

    def test_3_quick_stop_stops_a_running_move(self):
        self.assertTrue(self.trigger(DEVICE + "recover"))
        self.wait_state(OPERATION_ENABLED)
        self.assertTrue(self.trigger(DEVICE + "position_mode"))
        start = self.position()
        # about 20 s at the profile velocity from bus.yml: without the stop it still runs below
        target = COTargetDouble.Request(target=start / 1000.0 + 20.0)
        self.assertTrue(self.call(DEVICE + "target", COTargetDouble, target).success)
        deadline = time.monotonic() + 5.0
        while self.position() == start:
            self.assertLess(time.monotonic(), deadline, "setup: the slave does not move")
            time.sleep(0.05)
        self.assertTrue(self.trigger(DEVICE + "halt"))
        self.wait_state(QUICK_STOP_AT_STANDSTILL)
        stopped_at = self.position()
        time.sleep(0.5)
        self.assertEqual(self.position(), stopped_at)
        self.assertEqual(self.read(ACTUAL_VELOCITY), 0)
