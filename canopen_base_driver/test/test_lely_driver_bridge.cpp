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
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <system_error>
#include "canopen_base_driver/lely_driver_bridge.hpp"

namespace
{
struct TestBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;
  using ros2_canopen::LelyDriverBridge::OnBoot;
};

// A master on a virtual CAN bus without a slave: Boot() never produces an OnBoot().
class LelyDriverBridgeBoot : public ::testing::Test
{
protected:
  lely::io::IoGuard io_guard_;
  lely::io::Context ctx_;
  lely::io::Poll poll_{ctx_};
  lely::ev::Loop loop_{poll_.get_poll()};
  lely::ev::Executor exec_{loop_.get_executor()};
  lely::io::Timer timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanController ctrl_{timer_.get_clock()};
  lely::io::VirtualCanChannel chan_{ctx_, exec_};
  std::unique_ptr<lely::canopen::AsyncMaster> master_;
  std::unique_ptr<TestBridge> bridge_;

  void SetUp() override
  {
    chan_.open(ctrl_);
    master_ = std::make_unique<lely::canopen::AsyncMaster>(timer_, chan_, "master.dcf", "", 1);
    bridge_ = std::make_unique<TestBridge>(exec_, *master_, 2, "test", "master.dcf", "");
  }

  void TearDown() override
  {
    bridge_.reset();
    master_.reset();
  }

  void reboot()
  {
    try
    {
      bridge_->Boot();
    }
    catch (const std::exception &)
    {
      // The master was never started; only the bridge's own bookkeeping matters here.
    }
  }

  // The error code wait_for_boot() throws, 0 if it returns.
  int wait_for_boot_error()
  {
    try
    {
      bridge_->wait_for_boot();
      return 0;
    }
    catch (const std::system_error & e)
    {
      return e.code().value();
    }
  }
};

const int kTimeOut = static_cast<int>(ros2_canopen::LelyBridgeErrc::TimeOut);

// Makes the NMT service of a master accessible.
struct NmtAccess : lely::canopen::AsyncMaster
{
  using lely::canopen::AsyncMaster::nmt;
};

// The master boots node 2, which the test plays until it stops answering.
class LelyMasterDestroy : public LelyDriverBridgeBoot
{
protected:
  lely::io::VirtualCanChannel node_{ctx_, exec_};

  void send(uint32_t id, std::initializer_list<uint8_t> data)
  {
    can_msg msg = CAN_MSG_INIT;
    msg.id = id;
    for (uint8_t byte : data) msg.data[msg.len++] = byte;
    node_.write(msg);
  }

  // True once the master has sent an SDO request for this object to node 2.
  bool requested(uint16_t idx, uint8_t subidx)
  {
    for (int i = 0; i < 500; ++i)
    {
      loop_.run_for(std::chrono::milliseconds(10));
      can_msg msg;
      std::error_code ec;
      while (node_.read(&msg, nullptr, nullptr, 0, ec) == 1)
      {
        if (msg.id == 0x602 && msg.data[1] + (msg.data[2] << 8) == idx && msg.data[3] == subidx)
        {
          return true;
        }
      }
    }
    return false;
  }

  void start_master()
  {
    node_.open(ctrl_);
    master_->SetTimeout(std::chrono::minutes(1));  // the open request must not time out
    master_->Reset();
    // Restore the parameters of node 2 (0x1011:01) as first write of its configuration.
    master_->Write<uint32_t>(0x1F81, 2, 0x85);
    master_->Write<uint8_t>(0x1F8A, 2, 1);
  }

  // Leaves the request for the vendor-ID open.
  void boot_until_identity_check()
  {
    start_master();
    send(0x702, {0});
    ASSERT_TRUE(requested(0x1000, 0));
    send(0x582, {0x43, 0x00, 0x10, 0, 0, 0, 0, 0});
    ASSERT_TRUE(requested(0x1018, 1));
  }
};
}  // namespace

// Destroying the master aborts the open request. That must not end the boot a second time.
TEST_F(LelyMasterDestroy, DuringIdentityCheck)
{
  ASSERT_NO_FATAL_FAILURE(boot_until_identity_check());
  bridge_.reset();
  master_.reset();
}

TEST_F(LelyMasterDestroy, DuringConfiguration)
{
  ASSERT_NO_FATAL_FAILURE(boot_until_identity_check());
  send(0x582, {0x43, 0x18, 0x10, 1, 0x60, 0x03, 0, 0});
  ASSERT_TRUE(requested(0x1011, 1));
  bridge_.reset();
  master_.reset();
}

// An NMT reset of the master ends the open boot the same way.
TEST_F(LelyMasterDestroy, MasterResetDuringIdentityCheck)
{
  ASSERT_NO_FATAL_FAILURE(boot_until_identity_check());
  int boots = 0;
  master_->OnBoot([&](uint8_t, lely::canopen::NmtState, char, const std::string &) { ++boots; });
  master_->Reset();
  send(0x702, {0});
  EXPECT_TRUE(requested(0x1000, 0));  // the node is booted again
  EXPECT_EQ(boots, 0);                // the boot that the reset cut off is not reported
}

// From lely/co/nmt.h, which does not compile after Lely's C++ headers.
extern "C" int co_nmt_cfg_req(
  __co_nmt * nmt, uint8_t id, int timeout, void (*con)(__co_nmt *, uint8_t, uint32_t, void *),
  void * data);

// Whoever asked for a configuration may be gone, too, and must not get a report.
TEST_F(LelyMasterDestroy, DuringRequestedConfiguration)
{
  start_master();
  int reports = 0;
  auto count = [](__co_nmt *, uint8_t, uint32_t, void * n) { ++*static_cast<int *>(n); };
  ASSERT_EQ(co_nmt_cfg_req((*master_.*&NmtAccess::nmt)(), 2, 60000, count, &reports), 0);
  ASSERT_TRUE(requested(0x1011, 1));
  bridge_.reset();
  master_.reset();
  EXPECT_EQ(reports, 0);
}

// A failed boot reported after wait_for_boot() timed out must not answer the retry.
TEST_F(LelyDriverBridgeBoot, RetryIgnoresLateResultOfEarlierBoot)
{
  EXPECT_EQ(wait_for_boot_error(), kTimeOut);
  bridge_->OnBoot(lely::canopen::NmtState::BOOTUP, 'B', "late");
  reboot();
  EXPECT_EQ(wait_for_boot_error(), kTimeOut);
}

// A successful boot must not make the wait after the next Boot() return at once.
TEST_F(LelyDriverBridgeBoot, RebootWaitsForNewResult)
{
  bridge_->OnBoot(lely::canopen::NmtState::BOOTUP, 0, "");
  EXPECT_EQ(wait_for_boot_error(), 0);
  reboot();
  EXPECT_EQ(wait_for_boot_error(), kTimeOut);
}

// An SDO error thrown while submitting a write must reach the write future.
TEST_F(LelyDriverBridgeBoot, SdoWriteErrorReachesWriteFuture)
{
  ros2_canopen::COData data = {0x1017, 0, 100};
  auto f = bridge_->async_sdo_write(data);
  ASSERT_EQ(f.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_THROW(f.get(), lely::canopen::SdoError);
}
