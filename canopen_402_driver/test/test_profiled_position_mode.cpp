//    Copyright 2026 ros2_canopen contributors
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//
#include <gtest/gtest.h>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <future>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <memory>
#include <system_error>
#include <vector>
#include "canopen_402_driver/motor.hpp"
#include "canopen_402_driver/profiled_position_mode.hpp"

using ros2_canopen::ProfiledPositionMode;
using std::chrono::milliseconds;

// The mode with a master on a virtual CAN bus. The test plays the drive (node 2).
class ProfiledPosition : public ::testing::Test
{
protected:
  static constexpr uint16_t kNewPoint = 1 << ProfiledPositionMode::CW_NewPoint;
  static constexpr uint16_t kAcknowledged = ProfiledPositionMode::MASK_Acknowledged;

  lely::io::IoGuard io_guard_;
  lely::io::Context ctx_;
  lely::io::Poll poll_{ctx_};
  lely::ev::Loop loop_{poll_.get_poll()};
  lely::ev::Executor exec_{loop_.get_executor()};
  lely::io::Timer timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl_{timer_.get_clock()};
  lely::io::VirtualCanChannel chan_{ctx_, exec_};
  lely::io::VirtualCanChannel drive_{ctx_, exec_};
  std::unique_ptr<lely::canopen::AsyncMaster> master_;
  std::shared_ptr<ros2_canopen::LelyDriverBridge> bridge_;
  std::unique_ptr<ProfiledPositionMode> mode_;
  uint16_t control_word_ = 0;
  std::vector<int32_t> targets_;  // the targets that reached the drive

  void SetUp() override
  {
    chan_.open(ctrl_);
    drive_.open(ctrl_);
    master_ = std::make_unique<lely::canopen::AsyncMaster>(timer_, chan_, "master.dcf", "", 1);
    bridge_ = std::make_shared<ros2_canopen::LelyDriverBridge>(
      exec_, *master_, 2, "drive", "target_position.eds", "", milliseconds(200));
    mode_ = std::make_unique<ProfiledPositionMode>(bridge_);
    mode_->start();
  }

  void TearDown() override
  {
    mode_.reset();
    bridge_.reset();
    master_.reset();
  }

  // One cycle of the driver. Returns the result of write(): false keeps the halt bit set.
  bool cycle(uint16_t status_word, bool drive_answers = true)
  {
    mode_->read(status_word);
    auto done = std::async(
      std::launch::async,
      [this]
      {
        ros2_canopen::Mode::OpModeAccesser cw(control_word_);
        return mode_->write(cw);
      });
    while (done.wait_for(milliseconds(0)) != std::future_status::ready)
    {
      loop_.run_for(milliseconds(1));
      can_msg msg;
      std::error_code ec;
      while (drive_.read(&msg, nullptr, nullptr, 0, ec) == 1)
      {
        if (!drive_answers || msg.id != 0x602 || msg.data[0] != 0x23) continue;
        int32_t target;
        std::memcpy(&target, &msg.data[4], sizeof(target));
        targets_.push_back(target);
        can_msg answer = CAN_MSG_INIT;
        answer.id = 0x582;
        answer.len = 8;
        answer.data[0] = 0x60;
        std::memcpy(&answer.data[1], &msg.data[1], 3);
        drive_.write(answer);
      }
    }
    return done.get();
  }
};

// The master was never started, so Lely refuses the SDO, as it does while it boots the drive.
TEST_F(ProfiledPosition, RefusedFirstTargetDoesNotStartTheDrive)
{
  mode_->setTarget(1000);
  EXPECT_FALSE(cycle(0));
  EXPECT_FALSE(control_word_ & kNewPoint);

  master_->Reset();
  EXPECT_TRUE(cycle(0));
  EXPECT_TRUE(control_word_ & kNewPoint);
  EXPECT_EQ(targets_, std::vector<int32_t>({1000}));
}

TEST_F(ProfiledPosition, UnansweredTargetIsSentAgainBeforeTheDriveIsStarted)
{
  master_->Reset();
  mode_->setTarget(1000);
  EXPECT_TRUE(cycle(0));
  EXPECT_TRUE(control_word_ & kNewPoint);
  EXPECT_TRUE(cycle(kAcknowledged));
  EXPECT_FALSE(control_word_ & kNewPoint);

  mode_->setTarget(5000);
  EXPECT_TRUE(cycle(0, false));  // a move to 1000 that still runs is not halted
  EXPECT_FALSE(control_word_ & kNewPoint);

  EXPECT_TRUE(cycle(0));
  EXPECT_TRUE(control_word_ & kNewPoint);
  EXPECT_EQ(targets_, std::vector<int32_t>({1000, 5000}));
}
