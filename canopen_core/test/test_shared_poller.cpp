//    Copyright 2022 Harshavadan Deshpande
//                   Christoph Hellmann Santos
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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "canopen_core/shared_poller.hpp"

using ros2_canopen::SharedPoller;

class SharedPollerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("shared_poller_test");
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
  }
  void TearDown() override
  {
    executor_.reset();
    node_.reset();
    rclcpp::shutdown();
  }
  void spin_until(const std::function<bool()> & done)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < deadline)
    {
      executor_->spin_once(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(done());
  }
  size_t timer_count()
  {
    size_t count = 0;
    node_->for_each_callback_group(
      [&count](rclcpp::CallbackGroup::SharedPtr group)
      {
        group->find_timer_ptrs_if(
          [&count](const rclcpp::TimerBase::SharedPtr &)
          {
            ++count;
            return false;
          });
      });
    return count;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(SharedPollerTest, SamePeriodSharesOneTimerInRegistrationOrder)
{
  std::string order;
  SharedPoller poller(*node_);
  poller.add(5, [&order]() { order += 'a'; });
  poller.add(5, [&order]() { order += 'b'; });
  poller.add(5, [&order]() { order += 'c'; });
  EXPECT_EQ(timer_count(), 1u);
  spin_until([&order]() { return order.size() >= 6; });
  EXPECT_EQ(order.substr(0, 6), "abcabc");
}

TEST_F(SharedPollerTest, DifferentPeriodsGetTheirOwnTimer)
{
  SharedPoller poller(*node_);
  poller.add(5, []() {});
  poller.add(10, []() {});
  EXPECT_EQ(timer_count(), 2u);
}

TEST_F(SharedPollerTest, ThrowingPollDoesNotStopTheOthers)
{
  int calls = 0;
  SharedPoller poller(*node_);
  poller.add(5, []() { throw std::runtime_error("driver failure"); });
  poller.add(5, [&calls]() { ++calls; });
  spin_until([&calls]() { return calls >= 2; });
}

TEST_F(SharedPollerTest, StopWaitsForTheRunningPollAndPreventsNewOnes)
{
  std::atomic<bool> entered{false}, finished{false};
  std::atomic<int> calls{0};
  SharedPoller poller(*node_);
  poller.add(
    5,
    [&]()
    {
      ++calls;
      entered = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      finished = true;
    });
  std::thread spinner([this, &entered]() { spin_until([&entered]() { return entered.load(); }); });
  while (!entered) std::this_thread::yield();
  poller.stop();
  EXPECT_TRUE(finished);
  spinner.join();
  const int after_stop = calls;
  executor_->spin_some(std::chrono::milliseconds(50));
  EXPECT_EQ(calls, after_stop);
}
