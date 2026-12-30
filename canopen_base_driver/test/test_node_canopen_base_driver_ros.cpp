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

#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <rclcpp/executors.hpp>
#include <thread>
#include "canopen_base_driver/node_interfaces/node_canopen_base_driver.hpp"
#include "gtest/gtest.h"

namespace
{
class PollDriver : public ros2_canopen::node_interfaces::NodeCanopenBaseDriver<rclcpp::Node>
{
public:
  using NodeCanopenBaseDriver::activated_;
  using NodeCanopenBaseDriver::driver_mutex_;
  using NodeCanopenBaseDriver::emcy_queue_;
  using NodeCanopenBaseDriver::lely_driver_;
  using NodeCanopenBaseDriver::nmt_listener;
  using NodeCanopenBaseDriver::nmt_state_publisher_thread_;
  using NodeCanopenBaseDriver::node_id_;
  using NodeCanopenBaseDriver::NodeCanopenBaseDriver;
  using NodeCanopenBaseDriver::non_transmit_timeout_;
  using NodeCanopenBaseDriver::poll_timer_callback;
  using NodeCanopenBaseDriver::rpdo_queue_;
  int rpdos = 0;
  void on_rpdo(ros2_canopen::COData) override { rpdos++; }
};

struct NmtBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;
  using ros2_canopen::LelyDriverBridge::nmt_state_is_set;
  using ros2_canopen::LelyDriverBridge::OnState;
};
}  // namespace

// deactivate() drops the Lely driver (remove_from_master()) while the NMT listener thread waits
// for the next state. A state that arrives in that window must reach the callback with the node
// id, and the listener must then end instead of requesting the next state from a null driver.
TEST(NodeCanopenBaseDriver, NmtListenerEndsWhenLelyDriverIsRemoved)
{
  lely::io::IoGuard io_guard;
  lely::io::Context ctx;
  lely::io::Poll poll{ctx};
  lely::ev::Loop loop{poll.get_poll()};
  lely::ev::Executor exec{loop.get_executor()};
  lely::io::Timer timer{poll, exec, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl{timer.get_clock()};
  lely::io::VirtualCanChannel chan{ctx, exec};
  chan.open(ctrl);
  lely::canopen::AsyncMaster master{timer, chan, "master.dcf", "", 1};
  auto bridge = std::make_shared<NmtBridge>(exec, master, 2, "test", "master.dcf", "");
  bridge->nmt_state_is_set.store(true);

  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("Node");
  PollDriver driver(node.get());
  driver.node_id_ = 5;
  driver.non_transmit_timeout_ = std::chrono::milliseconds(100);
  driver.activated_.store(true);
  driver.lely_driver_ = bridge;
  int nmt_id = 0;
  driver.register_nmt_state_cb([&](lely::canopen::NmtState, uint8_t id) { nmt_id = id; });

  std::thread listener([&driver] { driver.nmt_listener(); });
  while (bridge->nmt_state_is_set.load())  // until the listener has requested a state
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  {
    // As remove_from_master() does; also waits until the listener has left async_request_nmt().
    std::scoped_lock<std::mutex> lock(driver.driver_mutex_);
    driver.lely_driver_.reset();
  }
  bridge->OnState(lely::canopen::NmtState::START);
  listener.join();
  EXPECT_EQ(nmt_id, 5);
  rclcpp::shutdown();
}

// One poll delivers every queued RPDO, and a poll that runs after deactivate() (the timer was
// canceled while its callback ran on another executor thread) finds the queues still there.
TEST(NodeCanopenBaseDriver, PollDrainsQueuesAndSurvivesDeactivate)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("Node");
  PollDriver driver(node.get());
  driver.nmt_state_publisher_thread_ = std::thread([] {});
  driver.emcy_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COEmcy>>();
  driver.rpdo_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COData>>();
  for (uint8_t i = 0; i < 25; i++)
  {
    driver.rpdo_queue_->push({0x6064, i, i});
  }
  driver.poll_timer_callback();
  EXPECT_EQ(driver.rpdos, 25);

  driver.deactivate(true);
  driver.poll_timer_callback();
  rclcpp::shutdown();
}

// deactivate() drops the Lely driver (remove_from_master()) before it cancels the poll timer, so a
// poll in that gap must pass the node id to the registered callbacks without the Lely driver.
TEST(NodeCanopenBaseDriver, PollCallbacksWithoutLelyDriver)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("Node");
  PollDriver driver(node.get());
  driver.node_id_ = 5;
  driver.emcy_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COEmcy>>();
  driver.rpdo_queue_ = std::make_shared<ros2_canopen::SafeQueue<ros2_canopen::COData>>();
  driver.emcy_queue_->push({0x8110, 0x11, {0, 0, 0, 0, 0}});
  driver.rpdo_queue_->push({0x6064, 0, 1});
  int emcy_id = 0;
  int rpdo_id = 0;
  driver.register_emcy_cb([&](ros2_canopen::COEmcy, uint8_t id) { emcy_id = id; });
  driver.register_rpdo_cb([&](ros2_canopen::COData, uint8_t id) { rpdo_id = id; });
  driver.poll_timer_callback();
  EXPECT_EQ(emcy_id, 5);
  EXPECT_EQ(rpdo_id, 5);
  rclcpp::shutdown();
}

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

// getMessage() must not read the message while another thread replaces it.
TEST(DiagnosticsCollector, GetMessageWhileUpdating)
{
  ros2_canopen::DiagnosticsCollector collector;
  const std::string short_msg(5, 's');
  const std::string long_msg(40, 'l');
  std::thread writer(
    [&]
    {
      for (int i = 0; i < 100000; i++)
      {
        collector.updateAll(0, i % 2 ? long_msg : short_msg, "k", "v");
      }
    });
  int torn = 0;
  for (int i = 0; i < 100000; i++)
  {
    const std::string msg = collector.getMessage();
    torn += !(msg.empty() || msg == short_msg || msg == long_msg);
  }
  writer.join();
  EXPECT_EQ(torn, 0);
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
