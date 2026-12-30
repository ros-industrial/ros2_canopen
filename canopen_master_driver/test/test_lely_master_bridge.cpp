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
#include <lely/co/type.h>
#include <cstring>
#include <future>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>
#include <new>
#include <thread>
#include "canopen_master_driver/lely_master_bridge.hpp"

// The first SDO request on a bridge built on dirty memory must not wait for a request that was
// never started. The master is never started, so the request fails at once into the future.
TEST(LelyMasterBridge, FirstSdoWriteDoesNotBlockOnDirtyMemory)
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

  // Leaked on failure: a blocked thread may still use it.
  void * buf = ::operator new(sizeof(ros2_canopen::LelyMasterBridge));
  std::memset(buf, 0xFF, sizeof(ros2_canopen::LelyMasterBridge));
  auto * bridge = new (buf) ros2_canopen::LelyMasterBridge(exec, timer, chan, "master.dcf", "", 1);

  auto done = std::make_shared<std::promise<std::future<bool>>>();
  auto returned = done->get_future();
  std::thread(
    [bridge, done] {
      done->set_value(bridge->async_write_sdo(2, {0x1017, 0, 100}, CO_DEFTYPE_UNSIGNED16));
    })
    .detach();
  ASSERT_EQ(returned.wait_for(std::chrono::seconds(1)), std::future_status::ready)
    << "async_write_sdo blocked on an uninitialized 'running' flag";
  try
  {
    returned.get().get();
    ADD_FAILURE() << "SDO write on a master that was never started succeeded";
  }
  catch (const lely::canopen::SdoError & e)
  {
    EXPECT_EQ(e.code(), lely::canopen::SdoErrc::NO_SDO);
  }

  bridge->~LelyMasterBridge();
  ::operator delete(buf);
}
