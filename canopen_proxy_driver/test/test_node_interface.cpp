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

#include <functional>
#include <memory>
#include <rclcpp/executors.hpp>
#include <string>
#include <thread>
#include <vector>
#include "canopen_proxy_driver/node_interfaces/node_canopen_proxy_driver.hpp"
#include "gtest/gtest.h"

TEST(NodeCanopenProxyDriver, test_good_sequence_advanced)
{
  rclcpp::init(0, nullptr);
  rclcpp::Node * node = new rclcpp::Node("Node");
  auto interface = new ros2_canopen::node_interfaces::NodeCanopenProxyDriver<rclcpp::Node>(node);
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

TEST(NodeCanopenBasicLifecycleMaster, test_good_sequence_advanced)
{
  rclcpp::init(0, nullptr);
  rclcpp_lifecycle::LifecycleNode * node = new rclcpp_lifecycle::LifecycleNode("Node");
  auto interface =
    new ros2_canopen::node_interfaces::NodeCanopenProxyDriver<rclcpp_lifecycle::LifecycleNode>(
      node);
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

/// Runs the poll cycle without a CAN master: the RPDO queue is filled by the test.
class PollableProxyDriver
: public ros2_canopen::node_interfaces::NodeCanopenProxyDriver<rclcpp::Node>
{
public:
  using NodeCanopenProxyDriver::NodeCanopenProxyDriver;
  void make_active()
  {
    emcy_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COEmcy>>();
    rpdo_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COData>>();
    activated_.store(true);
  }
  void receive(uint16_t index, uint32_t data) { rpdo_queue_->push({index, 0, data}); }
  void poll() { poll_timer_callback(); }
};

class ProxyDriverConfigTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("motor");
    driver_ = std::make_unique<PollableProxyDriver>(node_.get());
    interface().init();
  }
  void TearDown() override
  {
    driver_.reset();
    node_.reset();
    rclcpp::shutdown();
  }
  ros2_canopen::node_interfaces::NodeCanopenDriverInterface & interface() { return *driver_; }
  void configure(const std::string & extra)
  {
    node_->set_parameter(
      rclcpp::Parameter("config", "node_id: 1\ndcf: simple.eds\ndcf_path: ''\n" + extra));
    interface().configure();
  }
  void spin_until(const std::function<bool()> & done)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(done());
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<PollableProxyDriver> driver_;
};

TEST_F(ProxyDriverConfigTest, PublishesOnePollCycleAsOneMessageInOrder)
{
  configure("");

  std::vector<canopen_interfaces::msg::CODataArray> received;
  auto sub = node_->create_subscription<canopen_interfaces::msg::CODataArray>(
    "/motor/rpdo", 10,
    [&received](const canopen_interfaces::msg::CODataArray & msg) { received.push_back(msg); });
  driver_->make_active();
  spin_until([&sub]() { return sub->get_publisher_count() == 1; });

  driver_->poll();  // Nothing received: no empty message.
  driver_->receive(0x6041, 0x5237);
  driver_->receive(0x6064, 0xFFFF0000);
  driver_->poll();
  driver_->receive(0x6041, 0x4238);
  driver_->poll();
  spin_until([&received]() { return received.size() >= 2; });

  ASSERT_EQ(received.size(), 2u);
  ASSERT_EQ(received[0].data.size(), 2u);
  EXPECT_EQ(received[0].data[0].index, 0x6041);
  EXPECT_EQ(received[0].data[0].data, 0x5237u);
  EXPECT_EQ(received[0].data[1].index, 0x6064);
  EXPECT_EQ(received[0].data[1].data, 0xFFFF0000u);
  ASSERT_EQ(received[1].data.size(), 1u);
  EXPECT_EQ(received[1].data[0].data, 0x4238u);
}
