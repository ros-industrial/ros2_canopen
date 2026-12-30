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
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <lely/coapp/slave.hpp>
#include <lely/ev/fiber_exec.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/timer.hpp>
#include <lely/io2/vcan.hpp>

#include "canopen_402_driver/command.hpp"
#include "canopen_402_driver/motor.hpp"
#include "gtest/gtest.h"

using ros2_canopen::Command402;
using S = ros2_canopen::State402;

namespace
{
bool bit(uint16_t cw, int b) { return (cw >> b) & 1U; }

// Drive side of the CiA 402 power drive system FSA (IEC 61800-7-201), written from the
// controlword command table, independent of Command402's transition table.
S::InternalState drive_reacts(S::InternalState state, uint16_t previous_cw, uint16_t cw)
{
  switch (state)
  {
    case S::Start:
      return S::Not_Ready_To_Switch_On;
    case S::Not_Ready_To_Switch_On:
      return S::Switch_On_Disabled;
    case S::Fault_Reaction_Active:
      return S::Fault;
    case S::Fault:
      // Transition 15 needs a rising edge on the fault reset bit.
      return !bit(previous_cw, Command402::CW_Fault_Reset) && bit(cw, Command402::CW_Fault_Reset)
               ? S::Switch_On_Disabled
               : S::Fault;
    default:
      break;
  }
  if (bit(cw, Command402::CW_Fault_Reset)) return state;  // no command outside Fault

  enum Cmd
  {
    DisableVoltage,
    QuickStop,
    Shutdown,
    SwitchOn,  // also "disable operation"
    EnableOperation
  };
  Cmd cmd = !bit(cw, Command402::CW_Enable_Voltage)     ? DisableVoltage
            : !bit(cw, Command402::CW_Quick_Stop)       ? QuickStop
            : !bit(cw, Command402::CW_Switch_On)        ? Shutdown
            : !bit(cw, Command402::CW_Enable_Operation) ? SwitchOn
                                                        : EnableOperation;
  switch (state)
  {
    case S::Switch_On_Disabled:
      return cmd == Shutdown ? S::Ready_To_Switch_On : state;
    case S::Ready_To_Switch_On:
      if (cmd == DisableVoltage || cmd == QuickStop) return S::Switch_On_Disabled;
      return cmd == SwitchOn ? S::Switched_On : state;
    case S::Switched_On:
      if (cmd == DisableVoltage || cmd == QuickStop) return S::Switch_On_Disabled;
      if (cmd == Shutdown) return S::Ready_To_Switch_On;
      return cmd == EnableOperation ? S::Operation_Enable : state;
    case S::Operation_Enable:
      if (cmd == DisableVoltage) return S::Switch_On_Disabled;
      if (cmd == QuickStop) return S::Quick_Stop_Active;
      if (cmd == Shutdown) return S::Ready_To_Switch_On;
      return cmd == SwitchOn ? S::Switched_On : state;
    case S::Quick_Stop_Active:
      if (cmd == DisableVoltage) return S::Switch_On_Disabled;
      return cmd == EnableOperation ? S::Operation_Enable : state;
    default:
      return state;
  }
}

const std::vector<S::InternalState> kAllStates = {
  S::Start,       S::Not_Ready_To_Switch_On, S::Switch_On_Disabled, S::Ready_To_Switch_On,
  S::Switched_On, S::Operation_Enable,       S::Quick_Stop_Active,  S::Fault_Reaction_Active,
  S::Fault};

// Drives the model from `from` to `target`, checking that each hop Command402 announces is the
// state a compliant drive actually enters. Stale controlword bits from earlier commands must not
// matter (fault reset kept low so the reset edge is possible, as Motor402 ensures).
void expect_reaches(S::InternalState from, S::InternalState target)
{
  for (uint16_t initial_cw : {uint16_t{0x0000}, uint16_t{0x017F}})
  {
    SCOPED_TRACE(
      ::testing::Message() << "from " << from << " to " << target << " cw 0x" << std::hex
                           << initial_cw);
    S::InternalState state = from;
    uint16_t cw = initial_cw;
    for (int step = 0; step < 8 && state != target; ++step)
    {
      S::InternalState next = S::Unknown;
      uint16_t previous_cw = cw;
      ASSERT_TRUE(Command402::setTransition(cw, state, target, &next));
      state = drive_reacts(state, previous_cw, cw);
      ASSERT_EQ(state, next);
    }
    EXPECT_EQ(state, target);
  }
}
}  // namespace

// Enabling (init, enable, recover) works from every state, including a fault reset.
TEST(Command402, EnablesFromEveryState)
{
  for (auto from : kAllStates) expect_reaches(from, S::Operation_Enable);
}

// shutdown/disable/mode switches (targets below Operation Enabled) only take a single direct
// transition. Walking several steps to get there would energize a drive that is off, cut the
// braking of a running quick stop (transition 12) or reset a fault on the way, so those requests
// must fail and leave the controlword alone. Fault -> Switch On Disabled is the direct fault
// reset (transition 15) that shutdown uses.
TEST(Command402, ReachesLowerTargetsOnlyInOneDirectStep)
{
  const std::set<std::pair<S::InternalState, S::InternalState>> allowed = {
    {S::Not_Ready_To_Switch_On, S::Switch_On_Disabled},
    {S::Ready_To_Switch_On, S::Switch_On_Disabled},
    {S::Switched_On, S::Switch_On_Disabled},
    {S::Operation_Enable, S::Switch_On_Disabled},
    {S::Quick_Stop_Active, S::Switch_On_Disabled},
    {S::Fault, S::Switch_On_Disabled},
    {S::Switch_On_Disabled, S::Ready_To_Switch_On},
    {S::Switched_On, S::Ready_To_Switch_On},
    {S::Operation_Enable, S::Ready_To_Switch_On},
    {S::Ready_To_Switch_On, S::Switched_On},
    {S::Operation_Enable, S::Switched_On},
  };
  for (auto from : kAllStates)
  {
    for (auto to : {S::Switch_On_Disabled, S::Ready_To_Switch_On, S::Switched_On})
    {
      if (from == to) continue;
      SCOPED_TRACE(::testing::Message() << "from " << from << " to " << to);
      uint16_t cw = 0x0000;
      S::InternalState next = S::Unknown;
      if (allowed.count({from, to}))
      {
        ASSERT_TRUE(Command402::setTransition(cw, from, to, &next));
        EXPECT_EQ(next, to);
        EXPECT_EQ(drive_reacts(from, 0x0000, cw), to);
      }
      else
      {
        EXPECT_FALSE(Command402::setTransition(cw, from, to, &next));
        EXPECT_EQ(cw, 0x0000);
      }
    }
  }
}

// States the drive enters on its own are no command targets; they must not walk the enabling
// path (e.g. a misconfigured switching_state).
TEST(Command402, RejectsNonCommandableTargets)
{
  for (auto to : {S::Unknown, S::Not_Ready_To_Switch_On, S::Fault_Reaction_Active, S::Fault})
  {
    uint16_t cw = 0x0006;
    S::InternalState next = S::Unknown;
    EXPECT_FALSE(Command402::setTransition(cw, S::Switch_On_Disabled, to, &next)) << to;
    EXPECT_EQ(cw, 0x0006);
  }
}

TEST(Command402, QuickStopFromOperationEnabled)
{
  uint16_t cw = 0x000F;
  ASSERT_TRUE(Command402::setTransition(cw, S::Operation_Enable, S::Quick_Stop_Active, nullptr));
  EXPECT_EQ(drive_reacts(S::Operation_Enable, 0x000F, cw), S::Quick_Stop_Active);
}

TEST(Command402, RejectsQuickStopWithoutDirectTransition)
{
  uint16_t cw = 0;
  S::InternalState next = S::Unknown;
  EXPECT_FALSE(Command402::setTransition(cw, S::Switch_On_Disabled, S::Quick_Stop_Active, &next));
}

namespace
{
uint16_t statusword(S::InternalState state)
{
  switch (state)
  {
    case S::Switch_On_Disabled:
      return 0x0040;
    case S::Ready_To_Switch_On:
      return 0x0021;
    case S::Switched_On:
      return 0x0023;
    case S::Operation_Enable:
      return 0x0027;
    case S::Quick_Stop_Active:
      return 0x0007;
    case S::Fault_Reaction_Active:
      return 0x000F;
    case S::Fault:
      return 0x0008;
    default:
      return 0x0000;  // Not Ready To Switch On
  }
}

// The drive's PDOs: the controlword Motor402 wrote and the statusword it reads next.
struct DriveBridge : ros2_canopen::LelyDriverBridge
{
  using ros2_canopen::LelyDriverBridge::LelyDriverBridge;

  uint16_t controlword()
  {
    std::scoped_lock lock(dictionary_mutex_);
    return dictionary_->getVal<CO_DEFTYPE_UNSIGNED16>(0x6040, 0);
  }

  void set_statusword(uint16_t sw)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<uint16_t>(0x6041, 0, sw);
  }

  void set_velocity(int32_t velocity)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<int32_t>(0x606C, 0, velocity);
  }

  // As with a drive that has 0x606C in no TPDO: Motor402 reads it by SDO.
  void unmap_velocity() { pdo_map_->erase(0x606C); }

  // As with an EDS without 0x606C: every read of it fails.
  void remove_velocity()
  {
    std::scoped_lock lock(dictionary_mutex_);
    pdo_map_->erase(0x606C);
    co_obj_destroy(dictionary_->find(0x606C));
  }

  void set_supported_drive_modes(uint32_t modes)
  {
    std::scoped_lock lock(dictionary_mutex_);
    dictionary_->setVal<uint32_t>(0x6502, 0, modes);
  }
};

// The drive's SDO server.
struct Drive : lely::canopen::BasicSlave
{
  using lely::canopen::BasicSlave::BasicSlave;
  using lely::canopen::BasicSlave::OnRead;
};

struct TestMode : ros2_canopen::Mode
{
  using ros2_canopen::Mode::Mode;
  bool start() override { return true; }
  bool read(const uint16_t &) override { return true; }
  bool write(OpModeAccesser &) override { return true; }
};

// Motor402 on a master with a virtual CAN bus; the test plays the drive with drive_reacts().
// A Lely slave on the same bus answers SDO uploads of the statusword and the velocity; it never
// sends its PDOs.
class Motor402Drive : public ::testing::Test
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
  lely::io::Timer drive_timer_{poll_, exec_, CLOCK_MONOTONIC};
  lely::io::VirtualCanChannel drive_chan_{ctx_, exec_};
  std::unique_ptr<lely::canopen::AsyncMaster> master_;
  std::unique_ptr<Drive> drive_;
  std::thread loop_thread_;
  std::shared_ptr<DriveBridge> bridge_;
  std::shared_ptr<ros2_canopen::Motor402> motor_;
  std::shared_ptr<ros2_canopen::DiagnosticsCollector> diagnostics_ =
    std::make_shared<ros2_canopen::DiagnosticsCollector>();
  S::InternalState state_ = S::Switch_On_Disabled;
  uint16_t previous_cw_ = 0;
  uint16_t sw_flags_ = 0;                // extra statusword bits, e.g. target reached
  std::atomic<uint16_t> statusword_{0};  // 0x6041 by SDO
  std::atomic<int32_t> velocity_{0};     // 0x606C by SDO
  std::atomic<bool> abort_velocity_{false};
  std::atomic<int> velocity_reads_{0};  // SDO uploads of 0x606C, aborted ones too

  void SetUp() override
  {
    chan_.open(ctrl_);
    drive_chan_.open(ctrl_);
    master_ =
      std::make_unique<lely::canopen::AsyncMaster>(timer_, chan_, MOTOR402_MASTER_DCF, "", 1);
    drive_ = std::make_unique<Drive>(drive_timer_, drive_chan_, MOTOR402_DRIVE_EDS, "", 2);
    drive_->OnRead<uint16_t>(
      0x6041, 0,
      [this](uint16_t, uint8_t, uint16_t & sw)
      {
        sw = statusword_;
        return std::error_code();
      });
    drive_->OnRead<int32_t>(
      0x606C, 0,
      [this](uint16_t, uint8_t, int32_t & velocity)
      {
        velocity = velocity_;
        const bool aborted = abort_velocity_;
        ++velocity_reads_;
        return aborted ? make_error_code(lely::canopen::SdoErrc::DATA_DEV) : std::error_code();
      });
    drive_->Reset();
    loop_thread_ = std::thread(
      [this]
      {
        lely::ev::FiberThread fiber_thread;
        std::error_code ec;
        loop_.run(ec);
      });
    on_loop(
      [this]
      {
        bridge_ = std::make_shared<DriveBridge>(
          exec_, *master_, 2, "drive", MOTOR402_DRIVE_EDS, "", std::chrono::seconds(1));
        master_->Reset();
      });
    flush_bus();
    motor_ = std::make_shared<ros2_canopen::Motor402>(bridge_, S::Operation_Enable, 0);
    motor_->set_diagnostic_status_msgs(diagnostics_, true);
    set_state(S::Switch_On_Disabled);
  }

  void TearDown() override
  {
    motor_.reset();
    flush_bus();
    on_loop([this] { bridge_.reset(); });
    // Before the loop stops: their destructors wait for tasks that run there.
    master_.reset();
    drive_.reset();
    loop_.stop();
    loop_thread_.join();
  }

  // The frames arrive in order: after this answer none sent before, e.g. the drive's boot-up, is
  // still on its way. Lely crashes when one reaches a master that is being destroyed. The boot-up
  // itself cancels a read that is running, so read until there is an answer.
  void flush_bus()
  {
    uint16_t sw = 0;
    bool answered = false;
    for (int i = 0; i < 5 && !answered; ++i)
    {
      answered = bridge_->sync_sdo_read_typed<uint16_t>(0x6041, 0, sw, std::chrono::seconds(5));
    }
    EXPECT_TRUE(answered);
  }

  // The bridge is a FiberDriver: its fiber executor belongs to the thread that runs the loop.
  void on_loop(const std::function<void()> & f)
  {
    std::promise<void> done;
    exec_.post(
      [&]
      {
        f();
        done.set_value();
      });
    done.get_future().wait();
  }

  void set_state(S::InternalState state)
  {
    state_ = state;
    statusword_ = statusword(state) | sw_flags_;
    bridge_->set_statusword(statusword_);
    motor_->handleRead();
  }

  // Runs `request` while the drive reacts to every controlword write, one PDO cycle per
  // iteration as the driver's poll timer does. With `fault_returns`, the first fault reset is
  // accepted but the fault comes back within that cycle: the drive reports Fault Reaction
  // Active, then Fault, and Motor402 still has the fault reset bit set. The drive leaves Fault
  // Reaction Active without a command, so it stays there until `request` has seen it: a request
  // thread that wakes up later would find Fault again and never notice the lost reset.
  bool run(const std::function<bool()> & request, bool fault_returns = false)
  {
    auto result = std::async(std::launch::async, request);
    // Motor402 logs the next state, Fault, when it handles Fault Reaction Active.
    const std::string fault_reaction_seen = "State switched to: " + std::to_string(S::Fault);
    while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
    {
      if (
        state_ == S::Fault_Reaction_Active &&
        diagnostics_->getValue("cia402_state") != fault_reaction_seen)
      {
        continue;
      }
      motor_->handleWrite();
      uint16_t cw = bridge_->controlword();
      S::InternalState next = drive_reacts(state_, previous_cw_, cw);
      if (fault_returns && state_ == S::Fault && next == S::Switch_On_Disabled)
      {
        fault_returns = false;
        next = S::Fault_Reaction_Active;
      }
      previous_cw_ = cw;
      set_state(next);
    }
    EXPECT_FALSE(fault_returns) << "the drive never got a fault reset";
    return result.get();
  }

  // One PDO cycle for requests that return at once (halt only sets the controlword).
  void cycle()
  {
    motor_->handleWrite();
    uint16_t cw = bridge_->controlword();
    S::InternalState next = drive_reacts(state_, previous_cw_, cw);
    previous_cw_ = cw;
    set_state(next);
  }
};
}  // namespace

// Transition 15 (Fault -> Switch On Disabled) needs a new rising edge on the fault reset bit for
// every reset, also when the bit is still set from the previous attempt.
TEST_F(Motor402Drive, EnableResetsAFaultThatReturnsAfterTheReset)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Fault);
  EXPECT_TRUE(run([this] { return motor_->handleEnable(); }, true));
  EXPECT_EQ(state_, S::Operation_Enable);
}

TEST_F(Motor402Drive, RecoverResetsAFaultThatReturnsAfterTheReset)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  set_state(S::Fault);
  EXPECT_TRUE(run([this] { return motor_->handleRecover(); }, true));
  EXPECT_EQ(state_, S::Operation_Enable);
}

// 0x6502 has one bit per mode 1..32: other mode numbers are not supported, even with every
// bit set (and must not become a negative or too large shift count).
TEST_F(Motor402Drive, RejectsModesWithoutSupportedDriveModesBit)
{
  bridge_->set_supported_drive_modes(0xFFFFFFFF);
  for (uint16_t mode : {1, 0, 33}) motor_->registerMode<TestMode>(mode, mode);
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  EXPECT_TRUE(motor_->isModeSupported(1));
  for (uint16_t mode : {0, 33}) EXPECT_FALSE(motor_->isModeSupported(mode)) << mode;
}

// Quick Stop Active has no transition to Switched On. Once the quick stop reached standstill,
// disable switches the voltage off (transition 12) instead of failing.
TEST_F(Motor402Drive, DisableFromQuickStopSwitchesVoltageOffAtStandstill)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  sw_flags_ = 1 << S::SW_Target_reached;
  set_state(state_);
  EXPECT_TRUE(run([this] { return motor_->handleDisable(); }));
  EXPECT_EQ(state_, S::Switch_On_Disabled);
}

// Quick stop from constant speed in profile velocity mode: target reached is already set. The
// drive clears it while it brakes, or keeps it (the parameter).
class DisableWhileBraking : public Motor402Drive, public ::testing::WithParamInterface<bool>
{
};

TEST_P(DisableWhileBraking, SwitchesVoltageOffAtZeroVelocity)
{
  const uint16_t target_reached = 1 << S::SW_Target_reached;
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  bridge_->set_velocity(1000);
  ASSERT_TRUE(motor_->handleHalt());
  sw_flags_ = GetParam() ? target_reached : 0;
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  std::promise<void> started;
  auto result = std::async(
    std::launch::async,
    [&]
    {
      started.set_value();
      return motor_->handleDisable();
    });
  started.get_future().wait();
  for (int32_t velocity = 950; velocity > 0; velocity -= 50)
  {
    bridge_->set_velocity(velocity);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    cycle();
    ASSERT_EQ(state_, S::Quick_Stop_Active) << "voltage off at velocity " << velocity;
  }
  bridge_->set_velocity(0);
  sw_flags_ = target_reached;
  while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) cycle();
  EXPECT_TRUE(result.get());
  EXPECT_EQ(state_, S::Switch_On_Disabled);
}

INSTANTIATE_TEST_SUITE_P(KeepsTargetReached, DisableWhileBraking, ::testing::Bool());

// The same with a velocity that is read by SDO.
class DisableReadsVelocityBySdo : public Motor402Drive
{
protected:
  std::future<bool> result_;

  // After a failed assertion disable can still run, and it uses motor_.
  void TearDown() override
  {
    if (result_.valid()) result_.wait();
    Motor402Drive::TearDown();
  }

  // Starts disable in a quick stop from constant speed; the drive keeps target reached set.
  void start_disable()
  {
    ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
    bridge_->unmap_velocity();
    velocity_ = 1000;
    ASSERT_TRUE(motor_->handleHalt());
    sw_flags_ = 1 << S::SW_Target_reached;
    cycle();
    ASSERT_EQ(state_, S::Quick_Stop_Active);
    result_ = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  }

  // Disable goes on waiting with what the drive answers now. The first read may still have the
  // answer from before, the second has the new one, the third shows that disable did not end.
  void expect_waiting()
  {
    const int reads = velocity_reads_ + 3;
    while (velocity_reads_ < reads)
    {
      ASSERT_NE(result_.wait_for(std::chrono::milliseconds(1)), std::future_status::ready)
        << "disable ended, voltage " << (state_ == S::Quick_Stop_Active ? "on" : "off");
      cycle();
      ASSERT_EQ(state_, S::Quick_Stop_Active) << "voltage off while the drive brakes";
    }
  }

  void expect_voltage_off()
  {
    while (result_.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) cycle();
    EXPECT_TRUE(result_.get());
    EXPECT_EQ(state_, S::Switch_On_Disabled);
  }
};

TEST_F(DisableReadsVelocityBySdo, SwitchesVoltageOffAtZeroVelocity)
{
  ASSERT_NO_FATAL_FAILURE(start_disable());
  for (int32_t velocity : {1000, 500, 1})
  {
    SCOPED_TRACE(velocity);
    velocity_ = velocity;
    ASSERT_NO_FATAL_FAILURE(expect_waiting());
  }
  velocity_ = 0;
  expect_voltage_off();
}

// An aborted read is no standstill, also when the local copy of 0x606C is 0.
TEST_F(DisableReadsVelocityBySdo, WaitsWhileTheReadIsAborted)
{
  ASSERT_NO_FATAL_FAILURE(start_disable());
  ASSERT_NO_FATAL_FAILURE(expect_waiting());
  abort_velocity_ = true;
  ASSERT_NO_FATAL_FAILURE(expect_waiting());
  bridge_->set_velocity(0);
  ASSERT_NO_FATAL_FAILURE(expect_waiting());
  velocity_ = 0;
  abort_velocity_ = false;
  expect_voltage_off();
}

// The velocity of a held axis is noisy (the parameter): around zero without ever showing it, or
// on one side with a zero now and then. Each value lasts for several polls of the driver.
class DisableAtNoisyStandstill : public Motor402Drive,
                                 public ::testing::WithParamInterface<std::vector<int32_t>>
{
};

TEST_P(DisableAtNoisyStandstill, SwitchesVoltageOff)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  sw_flags_ = 1 << S::SW_Target_reached;
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  const std::vector<int32_t> noise = GetParam();
  bridge_->set_velocity(noise[0]);
  auto result = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  for (size_t i = 1; result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready;
       ++i)
  {
    bridge_->set_velocity(noise[(i / 32) % noise.size()]);
    cycle();
  }
  EXPECT_TRUE(result.get());
  EXPECT_EQ(state_, S::Switch_On_Disabled);
}

INSTANTIATE_TEST_SUITE_P(
  Noise, DisableAtNoisyStandstill,
  ::testing::Values(std::vector<int32_t>{2, -1}, std::vector<int32_t>{1, 2, 9, 1, 0}));

// The velocity is 0 when the call begins, then the axis creeps, e.g. under a hanging load: going
// from 0 to a negative velocity is no change of sign.
TEST_F(Motor402Drive, DisableWaitsWhileTheAxisCreeps)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  std::promise<void> started;
  auto result = std::async(
    std::launch::async,
    [&]
    {
      started.set_value();
      return motor_->handleDisable();
    });
  started.get_future().wait();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));  // for the first read, still 0
  bridge_->set_velocity(-3);
  sw_flags_ = 1 << S::SW_Target_reached;
  for (int i = 0; i < 20; ++i)
  {
    cycle();
    ASSERT_EQ(state_, S::Quick_Stop_Active) << "voltage off while the axis creeps";
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  bridge_->set_velocity(0);
  while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) cycle();
  EXPECT_TRUE(result.get());
  EXPECT_EQ(state_, S::Switch_On_Disabled);
}

// Without a velocity nothing shows that the axis stands still, even with target reached set.
TEST_F(Motor402Drive, DisableFailsWhenTheVelocityCannotBeRead)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  bridge_->remove_velocity();
  ASSERT_TRUE(motor_->handleHalt());
  sw_flags_ = 1 << S::SW_Target_reached;
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  EXPECT_FALSE(run([this] { return motor_->handleDisable(); }));
  EXPECT_EQ(state_, S::Quick_Stop_Active);
}

// Disable voltage would cut a quick stop that is still braking: without standstill, disable
// fails and the drive keeps braking. Guards the wait for bit 10; the old code failed here too.
TEST_F(Motor402Drive, DisableDoesNotCutARunningQuickStop)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  EXPECT_FALSE(run([this] { return motor_->handleDisable(); }));
  EXPECT_EQ(state_, S::Quick_Stop_Active);
}

// With quick stop option codes 0..4 the drive goes on to Switch On Disabled on its own, and it
// need not report target reached on the way.
TEST_F(Motor402Drive, DisableSucceedsWhenTheDriveLeavesQuickStopOnItsOwn)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  auto result = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  set_state(S::Switch_On_Disabled);
  ASSERT_EQ(result.wait_for(std::chrono::seconds(1)), std::future_status::ready);
  EXPECT_TRUE(result.get());
}

// A fault during the quick stop ends the wait: disable fails and leaves the fault alone,
// transition 15 (fault reset) is for ~/recover.
TEST_F(Motor402Drive, DisableDoesNotResetAFaultDuringQuickStop)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(motor_->handleHalt());
  cycle();
  ASSERT_EQ(state_, S::Quick_Stop_Active);
  auto result = std::async(std::launch::async, [this] { return motor_->handleDisable(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  set_state(S::Fault);
  while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) cycle();
  EXPECT_FALSE(result.get());
  cycle();
  cycle();
  EXPECT_EQ(state_, S::Fault);
}

// The controlword is a level. Enable left Switch On standing, then the drive fell back to Ready
// To Switch On (e.g. main power lost): after disable it must not switch on again (transition 3).
TEST_F(Motor402Drive, DisableDropsAStandingSwitchOn)
{
  ASSERT_TRUE(run([this] { return motor_->handleInit(); }));
  ASSERT_TRUE(run([this] { return motor_->handleDisable(); }));
  ASSERT_EQ(state_, S::Switched_On);
  set_state(S::Ready_To_Switch_On);
  EXPECT_TRUE(motor_->handleDisable());
  cycle();
  EXPECT_EQ(state_, S::Ready_To_Switch_On);
}

// Below Switched On the power stage is off already: disable must not energize the drive.
// From Ready To Switch On, walking up to Switched On (transition 3) would.
TEST_F(Motor402Drive, DisableLeavesAnAlreadyDisabledDriveAlone)
{
  for (S::InternalState state : {S::Switch_On_Disabled, S::Ready_To_Switch_On})
  {
    set_state(state);
    EXPECT_TRUE(motor_->handleDisable()) << state;
    cycle();
    EXPECT_NE(state_, S::Switched_On) << state;
  }
}
