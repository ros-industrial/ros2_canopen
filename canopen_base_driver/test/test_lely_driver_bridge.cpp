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
#include <functional>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <system_error>
#include <thread>
#include "canopen_base_driver/lely_driver_bridge.hpp"

namespace
{
using lely::canopen::SdoErrc;

struct TestBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;
  using ros2_canopen::LelyDriverBridge::OnBoot;
  using ros2_canopen::LelyDriverBridge::running;
  using ros2_canopen::LelyDriverBridge::sdo_cond;
  using ros2_canopen::LelyDriverBridge::sdo_mutex;
};

// True if the future is already ready and holds an SdoError with this abort code.
template <typename T>
bool holds_sdo_error(std::future<T> f, SdoErrc errc)
{
  if (f.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
  {
    return false;
  }
  try
  {
    f.get();
  }
  catch (const lely::canopen::SdoError & e)
  {
    return e.code() == errc;
  }
  return false;
}

// True if the SDO call returns within 1 s. A call still blocked then is released, so a failing
// test does not hang the test binary.
bool returns_within_1s(TestBridge & bridge, const std::function<void()> & call)
{
  std::promise<void> done;
  std::thread t(
    [&]
    {
      try
      {
        call();
      }
      catch (const lely::canopen::SdoError &)
      {
      }
      done.set_value();
    });
  bool returned = done.get_future().wait_for(std::chrono::seconds(1)) == std::future_status::ready;
  if (!returned)
  {
    std::scoped_lock<std::mutex> lck(bridge.sdo_mutex);
    bridge.running = false;
    bridge.sdo_cond.notify_all();
  }
  t.join();
  return returned;
}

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
}  // namespace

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

// An SDO of a type the bridge cannot convert (VISIBLE_STRING) must fail and free the SDO path.
TEST_F(LelyDriverBridgeBoot, UnsupportedTypeSdoFailsAndReleasesNextSdo)
{
  TestBridge types(exec_, *master_, 3, "types", "slave_types.eds", "");
  EXPECT_TRUE(holds_sdo_error(types.async_sdo_read({0x2000, 0, 0}), SdoErrc::TYPE_LEN));
  EXPECT_TRUE(returns_within_1s(
    types,
    [&] {
      EXPECT_TRUE(holds_sdo_error(types.async_sdo_write({0x2000, 0, 0}), SdoErrc::TYPE_LEN));
    }));
  EXPECT_TRUE(returns_within_1s(types, [&] { types.async_sdo_write({0x1017, 0, 100}); }));
}

// The master was never started, so Lely refuses the typed SDO (NO_SDO) when it is submitted.
TEST_F(LelyDriverBridgeBoot, RefusedTypedSdoWriteFailsAndReleasesNextSdo)
{
  std::future<bool> f;
  EXPECT_NO_THROW(f = bridge_->async_sdo_write_typed<uint16_t>(0x1017, 0, 100));
  EXPECT_TRUE(f.valid() && holds_sdo_error(std::move(f), SdoErrc::NO_SDO));
  EXPECT_TRUE(
    returns_within_1s(*bridge_, [&] { bridge_->async_sdo_write_typed<uint16_t>(0x1017, 0, 1); }));
}

TEST_F(LelyDriverBridgeBoot, RefusedTypedSdoReadFailsAndReleasesNextSdo)
{
  std::future<uint16_t> f;
  EXPECT_NO_THROW(f = bridge_->async_sdo_read_typed<uint16_t>(0x1017, 0));
  EXPECT_TRUE(f.valid() && holds_sdo_error(std::move(f), SdoErrc::NO_SDO));
  EXPECT_TRUE(
    returns_within_1s(*bridge_, [&] { bridge_->async_sdo_read_typed<uint16_t>(0x1017, 0); }));
}
