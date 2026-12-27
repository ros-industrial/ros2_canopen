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

"""cia402 fake slave fault injection and the 402 driver's recovery.

The statusword (0x6041) is read from the slave's object dictionary, the position
from the driver's joint_states.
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
SLAVE = "/cia402_node_1/"
CONTROLWORD = 0x6040
STATUSWORD = 0x6041
# CiA 402 states as (statusword mask, value)
OPERATION_ENABLED = (0x6F, 0x27)
FAULT = (0x4F, 0x08)
SWITCH_ON_DISABLED = (0x4F, 0x40)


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


class TestFaultInjection(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("test_fake_cia402_fault")
        cls.joint_state = None
        cls.node.create_subscription(
            JointState, DEVICE + "joint_states", lambda m: setattr(cls, "joint_state", m), 10
        )
        cls.ok = True
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()
        # the driver answers SDO requests only once the slave has booted
        deadline = time.monotonic() + 30.0
        while True:
            try:
                if cls.statusword() is not None and cls.joint_state is not None:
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
    def statusword(cls):
        request = CORead.Request(index=STATUSWORD, subindex=0)
        res = cls.call(DEVICE + "sdo_read", CORead, request)
        return res.data if res.success else None

    def position(self):
        return round(self.joint_state.position[0] * 1000.0)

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

    def sdo_write(self, index, subindex, value):
        request = COWrite.Request(index=index, subindex=subindex, data=value)
        self.assertTrue(self.call(DEVICE + "sdo_write", COWrite, request).success)

    def assert_sdo_answers(self, times=20):
        # One attempt each: the driver waits 20 ms for an SDO answer, and a drive answers while
        # it homes or moves.
        for i in range(times):
            request = CORead.Request(index=0x6064, subindex=0)
            res = self.call(DEVICE + "sdo_read", CORead, request, attempts=1)
            self.assertTrue(res.success, f"SDO read {i} got no answer")

    def error_register(self):
        res = self.call(DEVICE + "sdo_read", CORead, CORead.Request(index=0x1001, subindex=0))
        self.assertTrue(res.success)
        return res.data

    def test_1_injected_fault_shows_in_the_statusword(self):
        self.assertTrue(self.trigger(DEVICE + "init"))
        self.assert_sdo_answers()
        self.wait_state(OPERATION_ENABLED)
        self.assertTrue(self.trigger(SLAVE + "inject_fault"))
        self.wait_state(FAULT)
        # CiA 301: an error sets bit 0 (generic error) of the error register and sends an EMCY
        self.assertEqual(self.error_register() & 1, 1)

    def test_2_fault_stays_until_reset(self):
        time.sleep(1.0)
        self.wait_state(FAULT, timeout=0.5)

    def test_3_recover_resets_and_motion_resumes(self):
        self.assertTrue(self.trigger(DEVICE + "recover"))
        self.wait_state(OPERATION_ENABLED)
        # the fault reset clears the error (EMCY 0x0000, CiA 301)
        self.assertEqual(self.error_register(), 0)
        self.assertTrue(self.trigger(DEVICE + "position_mode"))
        start = self.position()
        target = COTargetDouble.Request(target=0.2)
        self.assertTrue(self.call(DEVICE + "target", COTargetDouble, target).success)
        deadline = time.monotonic() + 5.0
        while self.position() == start and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertNotEqual(self.position(), start, "slave did not move after recovery")

    def test_3b_recover_right_after_a_fault_reports_the_real_state(self):
        # The driver's cached statusword still shows Operation Enabled right after the fault.
        for _ in range(5):
            self.assertTrue(self.trigger(SLAVE + "inject_fault"))
            recovered = self.trigger(DEVICE + "recover")
            mask, value = OPERATION_ENABLED
            self.assertEqual(recovered, self.statusword() & mask == value)
            time.sleep(0.1)  # let the driver see the state before the next recover
            self.assertTrue(self.trigger(DEVICE + "recover"))
            self.wait_state(OPERATION_ENABLED)

    def test_4_answers_sdo_when_a_mode_switch_ends_a_move(self):
        # still in profile position mode from test_3
        start = self.position()
        target = COTargetDouble.Request(target=start / 1000.0 + 5.0)
        self.assertTrue(self.call(DEVICE + "target", COTargetDouble, target).success)
        deadline = time.monotonic() + 5.0
        while self.position() == start and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertNotEqual(self.position(), start, "slave did not start the move")
        self.assertTrue(self.trigger(DEVICE + "cyclic_position_mode"))
        # the slave must keep answering SDO while the old mode loop ends
        self.assert_sdo_answers()
        # the switch ended the move: csp holds the position it is given
        held = self.position()
        target = COTargetDouble.Request(target=held / 1000.0)
        self.assertTrue(self.call(DEVICE + "target", COTargetDouble, target).success)
        time.sleep(0.3)
        self.assertLessEqual(abs(self.position() - held), 5, "the profile move went on")

    def test_5_held_fault_reset_does_not_clear_a_new_fault(self):
        # The driver rewrites the controlword every cycle: invalidate the slave's RPDO 1
        # (bit 31 of its COB-ID) so that the controlwords written here stay.
        cob_id = self.call(DEVICE + "sdo_read", CORead, CORead.Request(index=0x1400, subindex=1))
        self.assertTrue(cob_id.success)
        self.sdo_write(0x1400, 1, cob_id.data | 0x80000000)
        self.sdo_write(CONTROLWORD, 0, 0x80)
        self.assertTrue(self.trigger(SLAVE + "inject_fault"))
        self.wait_state(FAULT)
        # bit 7 still set, no 0 -> 1 edge: no fault reset (CiA 402 transition 15)
        self.sdo_write(CONTROLWORD, 0, 0x80)
        time.sleep(0.2)
        self.wait_state(FAULT, timeout=0.5)
        # a new edge resets the fault
        self.sdo_write(CONTROLWORD, 0, 0x00)
        self.sdo_write(CONTROLWORD, 0, 0x80)
        self.wait_state(SWITCH_ON_DISABLED)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_slave_exits_cleanly(self, proc_info):
        # The slave used to abort (SIGABRT) when its CANopen loop ended with errno set.
        launch_testing.asserts.assertExitCodes(proc_info, process="cia402_slave_node")
