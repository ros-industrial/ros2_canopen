#    Copyright 2022 Christoph Hellmann Santos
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
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))  # noqa
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "launch"))  # noqa

import launch
import launch.actions
import launch.logging
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch.actions import DeclareLaunchArgument

import launch_ros
from launch_ros.ros_adapters import get_ros_node

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rclpy.exceptions import InvalidHandle


def generate_launch_description():
    path_to_test = os.path.dirname(__file__)

    node_id_arg = DeclareLaunchArgument(
        "node_id",
        default_value=TextSubstitution(text="2"),
        description="CANopen node id the mock slave shall have.",
    )

    slave_config_arg = DeclareLaunchArgument(
        "slave_config",
        default_value=TextSubstitution(
            text=os.path.join(path_to_test, "..", "config", "cia402_slave.eds")
        ),
        description="Path to eds file to be used for the slave.",
    )

    can_interface_name_arg = DeclareLaunchArgument(
        "can_interface_name",
        default_value=TextSubstitution(text="vcan0"),
        description="CAN interface to be used by mock slave.",
    )

    node_name_arg = DeclareLaunchArgument(
        "node_name",
        default_value=TextSubstitution(text="basic_slave_node"),
        description="Name of the node.",
    )

    slave_node = launch_ros.actions.LifecycleNode(
        name=LaunchConfiguration("node_name"),
        namespace="",
        package="canopen_fake_slaves",
        output="screen",
        executable="cia402_slave_node",
        parameters=[
            {
                "slave_config": LaunchConfiguration("slave_config"),
                "node_id": LaunchConfiguration("node_id"),
                "can_interface_name": LaunchConfiguration("can_interface_name"),
            }
        ],
    )

    def start_slave(context):
        # Request both transitions in a row. Activating on the node's "inactive" event would lose
        # the activation when launch is not connected to the event topic yet (ros2/rcl#1166).
        client = get_ros_node(context).create_client(
            ChangeState, slave_node.node_name + "/change_state"
        )

        def change_states():
            try:
                while not client.wait_for_service(timeout_sec=0.25):
                    if context.is_shutdown:
                        return
                for transition_id in (
                    Transition.TRANSITION_CONFIGURE,
                    Transition.TRANSITION_ACTIVATE,
                ):
                    request = ChangeState.Request(transition=Transition(id=transition_id))
                    future = client.call_async(request)
                    while not future.done():
                        if context.is_shutdown:
                            return
                        time.sleep(0.05)
                    if not future.result().success:
                        launch.logging.get_logger("launch.user").error(
                            f"{client.srv_name}: transition {transition_id} failed"
                        )
                        return
            except InvalidHandle:  # launch destroyed its node during shutdown
                pass

        threading.Thread(target=change_states, daemon=True).start()

    ld = launch.LaunchDescription()
    ld.add_action(node_id_arg)
    ld.add_action(slave_config_arg)
    ld.add_action(can_interface_name_arg)
    ld.add_action(node_name_arg)
    ld.add_action(slave_node)
    ld.add_action(launch.actions.OpaqueFunction(function=start_slave))
    return ld
