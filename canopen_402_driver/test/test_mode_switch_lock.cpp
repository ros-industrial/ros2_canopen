//    Copyright 2026 ros2_canopen contributors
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
#include <chrono>
#include <future>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <memory>
#include "canopen_402_driver/motor.hpp"
#include "canopen_base_driver/lely_driver_bridge.hpp"

using namespace std::chrono_literals;

// The event loop never runs, so every SDO request waits for its full timeout.
class ModeSwitchLock : public ::testing::Test
{
protected:
  static constexpr auto kSdoTimeout = 1000ms;

  lely::io::IoGuard io_guard_;
  lely::io::Context ctx_;
  lely::io::Poll poll_{ctx_};
  lely::ev::Loop loop_{poll_.get_poll()};
  lely::ev::Executor exec_{loop_.get_executor()};
  lely::io::Timer timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl_{timer_.get_clock()};
  lely::io::VirtualCanChannel chan_{ctx_, exec_};
  std::unique_ptr<lely::canopen::AsyncMaster> master_;
  std::shared_ptr<ros2_canopen::LelyDriverBridge> bridge_;

  void SetUp() override
  {
    chan_.open(ctrl_);
    master_ = std::make_unique<lely::canopen::AsyncMaster>(timer_, chan_, "master.dcf", "", 1);
    bridge_ = std::make_shared<ros2_canopen::LelyDriverBridge>(
      exec_, *master_, 2, "test", "mapped_status.eds", "", kSdoTimeout);
    master_->Reset();
  }

  void TearDown() override
  {
    bridge_.reset();
    master_.reset();
  }
};

// Status word and mode display are PDO-mapped, so a poll cycle needs nothing but the mode mutex.
TEST_F(ModeSwitchLock, PollIsNotBlockedWhileModeIsResetBySdo)
{
  ros2_canopen::Motor402 motor(bridge_, ros2_canopen::State402::Operation_Enable, 1);
  auto mode_switch = std::async(
    std::launch::async,
    [&motor]() { return motor.enterModeAndWait(ros2_canopen::MotorBase::No_Mode); });
  ASSERT_EQ(mode_switch.wait_for(100ms), std::future_status::timeout) << "SDO did not block";

  auto poll = std::async(std::launch::async, [&motor]() { motor.handleRead(); });
  EXPECT_EQ(poll.wait_for(200ms), std::future_status::ready);
  EXPECT_TRUE(mode_switch.get());
}
