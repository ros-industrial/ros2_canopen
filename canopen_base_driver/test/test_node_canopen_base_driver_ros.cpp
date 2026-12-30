//    Copyright 2022 Christoph Hellmann Santos
//
//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.

#include <rclcpp/executors.hpp>
#include <thread>
#include "canopen_base_driver/node_interfaces/node_canopen_base_driver.hpp"
#include "gtest/gtest.h"

TEST(NodeCanopenBaseDriver, test_good_sequence_advanced)
{
  rclcpp::init(0, nullptr);
  rclcpp::Node * node = new rclcpp::Node("Node");
  auto interface = new ros2_canopen::node_interfaces::NodeCanopenBaseDriver<rclcpp::Node>(node);
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  exec->add_node(node->get_node_base_interface());
  std::thread spinner = std::thread([exec] { exec->spin(); });

  auto iface = static_cast<ros2_canopen::node_interfaces::NodeCanopenDriverInterface *>(interface);

  EXPECT_NO_THROW(iface->init());

  rclcpp::Parameter container_name("container_name", "none");
  rclcpp::Parameter node_id("node_id", 1);
  rclcpp::Parameter timeout("non_transmit_timeout", 100);
  rclcpp::Parameter config(
    "config",
    "node_id: 1\ndriver: \"ros2_canopen::CanopenDriver\"\npackage: \"canopen_core\"\ndcf: "
    "\"simple.eds\"\ndcf_path: \"\"\n");
  node->set_parameter(container_name);
  node->set_parameter(node_id);
  node->set_parameter(timeout);
  node->set_parameter(config);
  EXPECT_NO_THROW(iface->configure());
  // Can't activate as master cannot be set.
  EXPECT_ANY_THROW(iface->activate());
  iface->shutdown();
  rclcpp::shutdown();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (spinner.joinable())
  {
    spinner.join();
  }
  exec->remove_node(node->get_node_base_interface());
  delete interface;
  delete node;
}

TEST(NodeCanopenBasicLifecycleMaster, test_good_sequence_advanced)
{
  rclcpp::init(0, nullptr);
  rclcpp_lifecycle::LifecycleNode * node = new rclcpp_lifecycle::LifecycleNode("Node");
  auto interface =
    new ros2_canopen::node_interfaces::NodeCanopenBaseDriver<rclcpp_lifecycle::LifecycleNode>(node);
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  exec->add_node(node->get_node_base_interface());
  std::thread spinner = std::thread([exec] { exec->spin(); });

  auto iface = static_cast<ros2_canopen::node_interfaces::NodeCanopenDriverInterface *>(interface);

  EXPECT_NO_THROW(iface->init());

  rclcpp::Parameter container_name("container_name", "none");
  rclcpp::Parameter node_id("node_id", 1);
  rclcpp::Parameter timeout("non_transmit_timeout", 100);
  rclcpp::Parameter config(
    "config",
    "node_id: 1\ndriver: \"ros2_canopen::CanopenDriver\"\npackage: \"canopen_core\"\ndcf: "
    "\"simple.eds\"\ndcf_path: \"\"\n");
  node->set_parameter(container_name);
  node->set_parameter(node_id);
  node->set_parameter(timeout);
  node->set_parameter(config);
  EXPECT_NO_THROW(iface->configure());
  // Can't activate as master cannot be set.
  EXPECT_ANY_THROW(iface->activate());
  rclcpp::shutdown();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (spinner.joinable())
  {
    spinner.join();
  }
  exec->remove_node(node->get_node_base_interface());
  delete interface;
  delete node;
}

// The hardware closes the output before the driver talks to the device for the first time.
TEST(NodeCanopenBaseDriver, pdo_output_state_set_before_init_is_kept)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::Node node("Node");
    ros2_canopen::node_interfaces::NodeCanopenBaseDriver<rclcpp::Node> driver(&node);
    ros2_canopen::node_interfaces::NodeCanopenDriverInterface & interface = driver;

    EXPECT_TRUE(driver.is_pdo_output_enabled());
    interface.set_pdo_output_enabled(false);
    interface.init();
    EXPECT_FALSE(driver.is_pdo_output_enabled());
  }
  rclcpp::shutdown();
}
