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
import tempfile
import time
import unittest

import launch_testing
import pytest
import rclpy
from ament_index_python import get_package_share_directory
from canopen_interfaces.msg import COData
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State
from std_srvs.srv import Trigger

HARDWARE = "canopen_test_system"


@pytest.mark.rostest
def generate_test_description():
    # Write once per second, so a heartbeat loss can start and end between two write() calls.
    share = get_package_share_directory("canopen_tests")
    with open(os.path.join(share, "config", "cia402_system", "ros2_controllers.yaml")) as f:
        config = f.read()
    assert "update_rate: 10 " in config
    config_dir = tempfile.mkdtemp()
    with open(os.path.join(config_dir, "ros2_controllers.yaml"), "w") as f:
        f.write(config.replace("update_rate: 10 ", "update_rate: 1 "))

    launch_desc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "cia402_system.launch.py")),
        # An absolute directory replaces the package share path in the launch file's path join.
        launch_arguments={"ros2_control_config_directory": config_dir}.items(),
    )
    return (LaunchDescription([launch_desc, launch_testing.actions.ReadyToTest()]), {})


class TestHeartbeatTimeout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_heartbeat_timeout")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        self.assertTrue(client.wait_for_service(timeout_sec=30.0), name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.node.destroy_client(client)
        self.assertIsNotNone(future.result(), name)
        return future.result()

    def hardware_state(self):
        res = self.call(
            ListHardwareComponents,
            "/controller_manager/list_hardware_components",
            ListHardwareComponents.Request(),
        )
        # Empty until the controller_manager has loaded the robot description
        return next((c.state.id for c in res.component if c.name == HARDWARE), None)

    def wait_for(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return True
            time.sleep(0.2)
        return False

    def activate(self):
        req = SetHardwareComponentState.Request(
            name=HARDWARE, target_state=State(id=State.PRIMARY_STATE_ACTIVE, label="active")
        )
        return self.call(
            SetHardwareComponentState, "/controller_manager/set_hardware_component_state", req
        ).ok

    def statusword_state(self):
        # CiA 402 state bits of the last statusword the drive sent (0x27 operation enabled,
        # 0x07 quick stop active, 0x40/0x60 switch on disabled).
        # spin_once() handles one message per call; take many, or the value goes stale.
        for _ in range(50):
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return None if self.statusword is None else self.statusword & 0x6F

    def pause_slave(self, paused):
        # A stopped process sends no heartbeat. The master resets the drive on the timeout, so it
        # boots again once it continues.
        signal = "-STOP" if paused else "-CONT"
        subprocess.run(["pkill", signal, "-f", "cia402_slave_node"], check=True)

    def spawners_done(self):
        spawner = ["pgrep", "-f", "controller_manager/spawner"]
        return subprocess.run(spawner, stdout=subprocess.DEVNULL).returncode == 1

    def test_1_short_heartbeat_loss(self):
        active = State.PRIMARY_STATE_ACTIVE
        self.assertTrue(self.wait_for(lambda: self.hardware_state() == active, 30.0))
        # The controller_manager can deadlock if the hardware deactivates during a controller
        # switch (ros2_control #3804).
        self.assertTrue(self.wait_for(self.spawners_done, 90.0))

        def on_rpdo(msg):
            if msg.index == 0x6041:
                self.statusword = msg.data

        self.statusword = None
        sub = self.node.create_subscription(COData, "/cia402_device_1/rpdo", on_rpdo, 10)
        try:
            self.assertTrue(self.call(Trigger, "/cia402_device_1/init", Trigger.Request()).success)
            self.assertTrue(self.wait_for(lambda: self.statusword_state() == 0x27, 10.0))

            # Longer than the 300 ms consumer time, so the timeout fires, but the heartbeat is
            # back before the next write() most of the time. The loss must still deactivate.
            self.pause_slave(True)
            time.sleep(0.4)
            self.pause_slave(False)

            inactive = State.PRIMARY_STATE_INACTIVE
            self.assertTrue(self.wait_for(lambda: self.hardware_state() == inactive, 5.0))
            # Deactivation halts the drive, which is reachable again. The quick stop option
            # code (0x605A) decides whether it stays in quick stop or switches the voltage off.
            halted = (0x07, 0x40, 0x60)
            self.assertTrue(self.wait_for(lambda: self.statusword_state() in halted, 5.0))
        finally:
            self.node.destroy_subscription(sub)

        # The heartbeat is back, so re-activation succeeds.
        self.assertTrue(self.activate())
        self.assertEqual(self.hardware_state(), active)

    def test_2_deactivate_on_heartbeat_timeout(self):
        active = State.PRIMARY_STATE_ACTIVE
        self.assertTrue(self.wait_for(lambda: self.hardware_state() == active, 30.0))

        self.pause_slave(True)
        try:
            inactive = State.PRIMARY_STATE_INACTIVE
            self.assertTrue(self.wait_for(lambda: self.hardware_state() == inactive, 10.0))
            self.assertFalse(self.activate())
        finally:
            self.pause_slave(False)

        self.assertTrue(self.wait_for(self.activate, 10.0))
        self.assertEqual(self.hardware_state(), active)
