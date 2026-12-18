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

#ifndef CIA402_SLAVE_HPP
#define CIA402_SLAVE_HPP
#include <lely/co/emcy.hpp>
#include <lely/co/nmt.hpp>
#include <lely/coapp/slave.hpp>
#include <lely/ev/co_task.hpp>
#include <lely/ev/loop.hpp>
#include <lely/io2/linux/can.hpp>
#include <lely/io2/posix/poll.hpp>
#include <lely/io2/sys/io.hpp>
#include <lely/io2/sys/sigset.hpp>
#include <lely/io2/sys/timer.hpp>

#include <atomic>
#include <cmath>
#include <mutex>
#include <thread>

#include "canopen_fake_slaves/base_slave.hpp"
#include "canopen_fake_slaves/motion_generator.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace lely;
using namespace std::chrono_literals;

namespace ros2_canopen
{

// Device units (x1000) as int32, saturated: an out-of-range float-to-int cast is undefined.
inline int32_t to_device_units(double value)
{
  return static_cast<int32_t>(
    std::lround(std::fmin(std::fmax(value * 1000.0, -2147483648.0), 2147483647.0)));
}

class CIA402MockSlave : public canopen::BasicSlave
{
public:
  explicit CIA402MockSlave(
    io::TimerBase & timer, io::CanChannelBase & chan, const ::std::string & dcf_txt,
    const ::std::string & dcf_bin = "", uint8_t id = 0xff)
  : canopen::BasicSlave(timer, chan, dcf_txt, dcf_bin, id)
  {
    state.store(InternalState::Not_Ready_To_Switch_On);
    status_word = 0x0;
    operation_mode.store(No_Mode);
    control_cycle_period = 0.01;
    actual_position = 0.0;
  }

  virtual ~CIA402MockSlave()
  {
    if (profiled_position_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined profiled_position_mode thread.");
      profiled_position_mode.join();
    }
    if (cyclic_position_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined cyclic_position_mode thread.");
      cyclic_position_mode.join();
    }
    if (interpolated_position_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
      interpolated_position_mode.join();
    }
    if (homing_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
      homing_mode.join();
    }
    if (profiled_velocity_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
      profiled_velocity_mode.join();
    }
    if (cyclic_velocity_mode.joinable())
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined cyclic_velocity_mode thread.");
      cyclic_velocity_mode.join();
    }
  }

protected:
  enum InternalState
  {
    Unknown = 0,
    Start = 0,
    Not_Ready_To_Switch_On = 1,
    Switch_On_Disabled = 2,
    Ready_To_Switch_On = 3,
    Switched_On = 4,
    Operation_Enable = 5,
    Quick_Stop_Active = 6,
    Fault_Reaction_Active = 7,
    Fault = 8,
  };

  enum StatusWord
  {
    SW_Ready_To_Switch_On = 0,
    SW_Switched_On = 1,
    SW_Operation_enabled = 2,
    SW_Fault = 3,
    SW_Voltage_enabled = 4,
    SW_Quick_stop = 5,
    SW_Switch_on_disabled = 6,
    SW_Warning = 7,
    SW_Manufacturer_specific0 = 8,
    SW_Remote = 9,
    SW_Target_reached = 10,
    SW_Internal_limit = 11,
    SW_Operation_mode_specific0 = 12,
    SW_Operation_mode_specific1 = 13,
    SW_Manufacturer_specific1 = 14,
    SW_Manufacturer_specific2 = 15
  };
  enum ControlWord
  {
    CW_Switch_On = 0,
    CW_Enable_Voltage = 1,
    CW_Quick_Stop = 2,
    CW_Enable_Operation = 3,
    CW_Operation_mode_specific0 = 4,
    CW_Operation_mode_specific1 = 5,
    CW_Operation_mode_specific2 = 6,
    CW_Fault_Reset = 7,
    CW_Halt = 8,
    CW_Operation_mode_specific3 = 9,
    // CW_Reserved1=10,
    CW_Manufacturer_specific0 = 11,
    CW_Manufacturer_specific1 = 12,
    CW_Manufacturer_specific2 = 13,
    CW_Manufacturer_specific3 = 14,
    CW_Manufacturer_specific4 = 15,
  };

  enum OperationMode
  {
    No_Mode = 0,
    Profiled_Position = 1,
    Velocity = 2,
    Profiled_Velocity = 3,
    Profiled_Torque = 4,
    Reserved = 5,
    Homing = 6,
    Interpolated_Position = 7,
    Cyclic_Synchronous_Position = 8,
    Cyclic_Synchronous_Velocity = 9,
    Cyclic_Synchronous_Torque = 10,
  };

  enum CiaRegister : uint16_t
  {
    ControlWord = 0x6040,
    StatusWord = 0x6041,
    OperationMode = 0x6060,
    ModeOfOperationDisplay = 0x6061,
    ActualPosition = 0x6064,
    ActualVelocity = 0x606C,
    TargetPosition = 0x607A,
    SoftwarePositionLimits = 0x607D,
    ProfileVelocity = 0x6081,
    ProfileAcceleration = 0x6083,
    InterpolationDataRecord = 0x60C1,
    InterpolationTimePeriod = 0x60C2,
    PositionOffset = 0x60B0,
    TargetVelocity = 0x60FF,
  };

  std::atomic<bool> is_relative;
  std::atomic<bool> is_running;
  std::atomic<bool> is_halt;
  std::atomic<bool> is_new_set_point;
  std::atomic<int8_t> operation_mode;
  std::atomic<int8_t> old_operation_mode{No_Mode};

  std::mutex w_mutex;
  uint16_t status_word;
  uint16_t control_word = 0;
  bool fault_reset_edge = false;  // the last controlword write raised bit 7 (0 -> 1)
  std::atomic<InternalState> state;

  std::thread profiled_position_mode;
  std::thread profiled_velocity_mode;
  std::thread cyclic_position_mode;
  std::thread cyclic_velocity_mode;
  std::thread interpolated_position_mode;
  std::thread homing_mode;

  double cycle_time;

  std::mutex in_mode_mutex;
  double actual_position;
  double actual_speed;
  double acceleration;
  double control_cycle_period;

  void run_profiled_position_mode()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "run_profiled_position_mode");
    double profile_speed =
      static_cast<double>(((uint32_t)(*this)[CiaRegister::ProfileVelocity][0])) / 1000;
    double profile_accerlation =
      static_cast<double>(((uint32_t)(*this)[CiaRegister::ProfileAcceleration][0])) / 1000;
    double actual_position =
      static_cast<double>(((int32_t)(*this)[CiaRegister::ActualPosition][0])) / 1000.0;
    double target_position =
      static_cast<double>(((int32_t)(*this)[CiaRegister::TargetPosition][0])) / 1000.0;
    double actual_speed =
      static_cast<double>(((int32_t)(*this)[CiaRegister::ActualVelocity][0])) / 1000.0;
    RCLCPP_INFO(
      rclcpp::get_logger("cia402_slave"), "Profile_Speed %f, Profile Acceleration: %f",
      profile_speed, profile_accerlation);

    while ((state.load() == InternalState::Operation_Enable) &&
           (operation_mode.load() == Profiled_Position) && (rclcpp::ok()))
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      target_position =
        static_cast<double>(((int32_t)(*this)[CiaRegister::TargetPosition][0])) / 1000.0;
      clear_status_bit(SW_Operation_mode_specific0);
      set_status_bit(SW_Voltage_enabled);
      set_status_bit(SW_Remote);
      if (target_position != actual_position)
      {
        clear_status_bit(SW_Operation_mode_specific0);
        {
          std::scoped_lock<std::mutex> lock(w_mutex);
          // a quick stop that came first keeps its standstill bit
          if (state.load() == InternalState::Operation_Enable)
            status_word &= ~(1U << SW_Target_reached);
          (*this)[CiaRegister::StatusWord][0] = status_word;
          this->TpdoEvent(1);
        }
        is_new_set_point.store(false);
        RCLCPP_INFO(
          rclcpp::get_logger("cia402_slave"), "Move from %f to %f", actual_position,
          target_position);
        {
          MotionGenerator gen(profile_accerlation, profile_speed, actual_position);

          while (!gen.getFinished() && state.load() == InternalState::Operation_Enable)
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            actual_position = gen.update(target_position);
            actual_speed = gen.getVelocity();
            (*this)[CiaRegister::ActualPosition][0] = (int32_t)(actual_position * 1000);
            (*this)[CiaRegister::ActualVelocity][0] = (int32_t)(actual_speed * 1000);
          }
        }
        // quick stop, fault or disable: the move ends where it is
        if (state.load() != InternalState::Operation_Enable)
        {
          (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
          break;
        }
        RCLCPP_INFO(
          rclcpp::get_logger("cia402_slave"), "Reached target position %f", actual_position);
        clear_status_bit(SW_Operation_mode_specific0);
        set_status_bit(SW_Target_reached);
        {
          std::scoped_lock<std::mutex> lock(w_mutex);
          (*this)[CiaRegister::StatusWord][0] = status_word;
          this->TpdoEvent(1);
        }
      }
    }
  }
  void run_cyclic_position_mode()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "run_cyclic_position_mode");
    int32_t min_pos = (int32_t)(*this)[CiaRegister::SoftwarePositionLimits][1];
    int32_t max_pos = (int32_t)(*this)[CiaRegister::SoftwarePositionLimits][2];
    uint8_t int_period = (*this)[CiaRegister::InterpolationTimePeriod][1];
    int32_t offset = (*this)[CiaRegister::PositionOffset][0];
    int8_t index = (*this)[CiaRegister::InterpolationTimePeriod][2];

    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Lower Software Limit: %d", min_pos);
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Upper Software Limit: %d", max_pos);
    RCLCPP_INFO(
      rclcpp::get_logger("cia402_slave"), "Control Cycle: %hhu + 10^%hhd", int_period, index);
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Offset: %d", offset);

    // Limits are disabled when min >= max (e.g. 0/0 on a continuous axis).
    const bool limited = min_pos < max_pos;
    const double cp_min_position = min_pos / 1000.0;
    const double cp_max_position = max_pos / 1000.0;
    const double cp_interpolation_period = int_period * std::pow(10.0, index);
    const double cp_offset = offset / 1000.0;
    const int ccp_millis = (int)(control_cycle_period * 1000.0);
    // A new target is reached in one interpolation period, at constant speed.
    const double fraction = cp_interpolation_period > control_cycle_period
                              ? control_cycle_period / cp_interpolation_period
                              : 1.0;
    // Continue from the reported position (homing or another mode may have moved it).
    actual_position = static_cast<int32_t>((*this)[CiaRegister::ActualPosition][0]) / 1000.0;
    double last_target = actual_position;
    double step = 0.0;
    while ((state.load() == InternalState::Operation_Enable) &&
           (operation_mode.load() == Cyclic_Synchronous_Position) && (rclcpp::ok()))
    {
      double target_position =
        static_cast<int32_t>((*this)[CiaRegister::TargetPosition][0]) / 1000.0 - cp_offset;
      if (limited)
      {
        target_position = std::min(std::max(target_position, cp_min_position), cp_max_position);
      }
      if (target_position != last_target)
      {
        last_target = target_position;
        step = (target_position - actual_position) * fraction;
      }
      const double remaining = target_position - actual_position;
      const double increment = std::abs(step) < std::abs(remaining) ? step : remaining;
      actual_position += increment;
      (*this)[CiaRegister::ActualVelocity][0] = to_device_units(increment / control_cycle_period);
      (*this)[CiaRegister::ActualPosition][0] = to_device_units(actual_position);
      std::this_thread::sleep_for(std::chrono::milliseconds(ccp_millis));
    }
    (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
  }

  void run_interpolated_position_mode()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "run_interpolated_position_mode");
    // Retrieve parameters from the object dictionary
    double interpolation_period =
      static_cast<double>((uint8_t)(*this)[CiaRegister::InterpolationTimePeriod][1]);
    double target_position =
      static_cast<double>((int32_t)(*this)[CiaRegister::InterpolationDataRecord][1]);

    // int32_t offset = (*this)[CiaRegister::PositionOffset][0];

    // Convert parameters to SI units
    interpolation_period *=
      std::pow(10.0, static_cast<double>((int8_t)(*this)[CiaRegister::InterpolationTimePeriod][2]));
    target_position /= 1000.0;
    double actual_position =
      static_cast<double>((int32_t)(*this)[CiaRegister::ActualPosition][0]) / 1000.0;

    RCLCPP_INFO(
      rclcpp::get_logger("cia402_slave"), "Interpolation Period: %f", interpolation_period);
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Target position: %f", target_position);

    while ((state.load() == InternalState::Operation_Enable) &&
           (operation_mode.load() == Interpolated_Position) && (rclcpp::ok()))
    {
      std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(interpolation_period * 1000)));

      target_position =
        static_cast<double>((int32_t)(*this)[CiaRegister::InterpolationDataRecord][1]) / 1000.0;

      if (target_position != actual_position)
      {
        double position_delta = target_position - actual_position;
        double position_increment = position_delta / 20;
        clear_status_bit(SW_Operation_mode_specific0);
        {
          std::scoped_lock<std::mutex> lock(w_mutex);
          // a quick stop that came first keeps its standstill bit
          if (state.load() == InternalState::Operation_Enable)
            status_word &= ~(1U << SW_Target_reached);
          (*this)[CiaRegister::StatusWord][0] = status_word;
          this->TpdoEvent(1);
        }

        while ((std::abs(actual_position - target_position) > 0.001) &&
               (state.load() == InternalState::Operation_Enable) && (rclcpp::ok()))
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          actual_position += position_increment;
          (*this)[CiaRegister::ActualPosition][0] = static_cast<int32_t>(actual_position * 1000);
          (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(position_increment * 1000);
        }
        if (state.load() != InternalState::Operation_Enable)
        {
          (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
          break;
        }

        actual_position = target_position;

        RCLCPP_DEBUG(rclcpp::get_logger("cia402_slave"), "Reached target: %f", actual_position);
        clear_status_bit(SW_Operation_mode_specific0);
        set_status_bit(SW_Target_reached);
        {
          std::lock_guard<std::mutex> lock(w_mutex);
          (*this)[CiaRegister::StatusWord][0] = status_word;
          this->TpdoEvent(1);
        }
      }
    }
  }

  void run_profile_velocity_mode()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "run_profile_velocity_mode");
    double actual_position =
      static_cast<double>(((int32_t)(*this)[CiaRegister::ActualPosition][0])) / 1000.0;
    double target_velocity =
      static_cast<double>(((int32_t)(*this)[CiaRegister::TargetVelocity][0])) / 1000.0;
    double old_target = target_velocity;
    double control_cycle_period_d = 0.01;
    while ((state.load() == InternalState::Operation_Enable) &&
           (operation_mode.load() == Profiled_Velocity) && (rclcpp::ok()))
    {
      target_velocity =
        static_cast<double>(((int32_t)(*this)[CiaRegister::TargetVelocity][0])) / 1000.0;
      if (old_target != target_velocity)
      {
        old_target = target_velocity;
        RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "New target velocity: %f", target_velocity);
      }
      (*this)[CiaRegister::ActualVelocity][0] = (int32_t)(target_velocity * 1000);
      // Integrate in double: re-reading the integer register every cycle truncated
      // velocities below one device unit per cycle to standstill.
      // Stop at the int32 limits of 0x6064, so reversing moves away from them at once.
      actual_position = std::fmin(
        std::fmax(actual_position + target_velocity * control_cycle_period_d, -2147483.648),
        2147483.647);
      (*this)[CiaRegister::ActualPosition][0] = to_device_units(actual_position);
      std::this_thread::sleep_for(
        std::chrono::milliseconds(((int32_t)(control_cycle_period_d * 1000.0))));
    }
    (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Leaving run_profile_velocity_mode");
  }

  void run_cyclic_velocity_mode()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "run_cyclic_velocity_mode");
    const int ccp_millis = (int)(control_cycle_period * 1000.0);
    // Integrate in double: re-reading the integer position register every cycle would
    // truncate velocities below one device unit per cycle to standstill.
    actual_position = static_cast<int32_t>((*this)[CiaRegister::ActualPosition][0]) / 1000.0;
    while ((state.load() == InternalState::Operation_Enable) &&
           (operation_mode.load() == Cyclic_Synchronous_Velocity) && (rclcpp::ok()))
    {
      const int32_t target_velocity = (*this)[CiaRegister::TargetVelocity][0];
      // Stop at the int32 limits of 0x6064, so reversing moves away from them at once.
      actual_position = std::fmin(
        std::fmax(actual_position + target_velocity / 1000.0 * control_cycle_period, -2147483.648),
        2147483.647);
      (*this)[CiaRegister::ActualVelocity][0] = target_velocity;
      (*this)[CiaRegister::ActualPosition][0] = to_device_units(actual_position);
      std::this_thread::sleep_for(std::chrono::milliseconds(ccp_millis));
    }
    (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
  }

  void run_homing_mode()
  {
    bool homed = false;
    while ((state.load() == InternalState::Operation_Enable) && (operation_mode.load() == Homing) &&
           (rclcpp::ok()))
    {
      bool start_homing = control_word & CW_Operation_mode_specific0;

      if (start_homing && !homed)
      {
        set_status_bit(SW_Manufacturer_specific1);  // Motor active
      }
      else
      {
        homed = false;
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(w_mutex);
        (*this)[CiaRegister::StatusWord][0] = status_word;
        this->TpdoEvent(1);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));

      if (start_homing)
      {
        clear_status_bit(SW_Manufacturer_specific1);  // Motor inactive
        set_status_bit(SW_Target_reached);            // Homing complete
        set_status_bit(SW_Operation_mode_specific0);  // Homing attained
        (*this)[CiaRegister::StatusWord][0] = status_word;
        (*this)[CiaRegister::ActualPosition][0] = static_cast<int32_t>(0);
        (*this)[CiaRegister::ActualVelocity][0] = static_cast<int32_t>(0);
        homed = true;
      }
    }
  }

  void set_new_status_word_and_state()
  {
    switch (state.load())
    {
      case InternalState::Not_Ready_To_Switch_On:
        on_not_ready_to_switch_on();
        break;
      case InternalState::Switch_On_Disabled:
        on_switch_on_disabled();
        break;
      case InternalState::Ready_To_Switch_On:
        on_ready_to_switch_on();
        break;
      case InternalState::Switched_On:
        on_switched_on();
        break;
      case InternalState::Operation_Enable:
        on_operation_enabled();
        break;
      case InternalState::Quick_Stop_Active:
        on_quickstop_active();
        break;
      case InternalState::Fault_Reaction_Active:
        break;
      case InternalState::Fault:
        // Transition 15 fires on a 0 -> 1 edge of fault reset (bit 7), not on a held bit.
        if (fault_reset_edge)
        {
          set_switch_on_disabled();
          // EMCY 0x0000 (error reset) and 0x1001 = 0, CiA 301. CONMT wraps the same C object.
          if (auto emcy = reinterpret_cast<CONMT *>(this->nmt())->getEmcy()) emcy->clear();
        }
        break;
      default:
        break;
    }
  }

  void set_status_bit(int bit)
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    status_word |= 1UL << bit;
  }

  void clear_status_bit(int bit)
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    status_word &= ~(1UL << bit);
  }

  void set_switch_on_disabled()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Switch_On_Disabled");
    state.store(InternalState::Switch_On_Disabled);
    clear_status_bit(SW_Ready_To_Switch_On);
    clear_status_bit(SW_Switched_On);
    clear_status_bit(SW_Operation_enabled);
    clear_status_bit(SW_Fault);
    set_status_bit(SW_Switch_on_disabled);
  }

  void set_ready_to_switch_on()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Ready_To_Switch_On");
    state.store(InternalState::Ready_To_Switch_On);
    set_status_bit(SW_Ready_To_Switch_On);
    clear_status_bit(SW_Switched_On);
    clear_status_bit(SW_Operation_enabled);
    clear_status_bit(SW_Fault);
    set_status_bit(SW_Quick_stop);
    clear_status_bit(SW_Switch_on_disabled);
  }

  void set_switch_on()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Switched_On");
    state.store(InternalState::Switched_On);
    set_status_bit(SW_Ready_To_Switch_On);
    set_status_bit(SW_Switched_On);
    clear_status_bit(SW_Operation_enabled);
    clear_status_bit(SW_Fault);
    set_status_bit(SW_Quick_stop);
    clear_status_bit(SW_Switch_on_disabled);
  }

  void set_operation_enabled()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Operation_Enable");
    if (state.load() != InternalState::Operation_Enable)
    {
      // The mode loops exit when Operation Enabled is left; force a restart on re-entry.
      old_operation_mode.store(No_Mode);
    }
    state.store(InternalState::Operation_Enable);
    set_status_bit(SW_Ready_To_Switch_On);
    set_status_bit(SW_Switched_On);
    set_status_bit(SW_Operation_enabled);
    clear_status_bit(SW_Fault);
    set_status_bit(SW_Quick_stop);
    clear_status_bit(SW_Switch_on_disabled);
  }

  void set_quick_stop()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Quick_Stop_Active");
    state.store(InternalState::Quick_Stop_Active);
    set_status_bit(SW_Ready_To_Switch_On);
    set_status_bit(SW_Switched_On);
    set_status_bit(SW_Operation_enabled);
    clear_status_bit(SW_Fault);
    clear_status_bit(SW_Quick_stop);
    clear_status_bit(SW_Switch_on_disabled);
    set_status_bit(SW_Target_reached);  // the fake stops instantly
    // Quick stop option code 0..4: after stopping, the drive switches the voltage off on its
    // own (transition 12). 5..8 or no 0x605A: it stays in Quick Stop Active.
    int16_t option = 5;
    try
    {
      option = (*this)[0x605A][0];
    }
    catch (const std::exception &)
    {
    }
    if (option >= 0 && option <= 4) set_switch_on_disabled();
  }

  /// Transition 13: statusword xxxx xxxx x0xx 1111.
  void set_fault_reaction_active()
  {
    state.store(InternalState::Fault_Reaction_Active);
    std::scoped_lock<std::mutex> lock(w_mutex);
    status_word &= ~(1U << SW_Switch_on_disabled);
    status_word |= (1U << SW_Ready_To_Switch_On) | (1U << SW_Switched_On) |
                   (1U << SW_Operation_enabled) | (1U << SW_Fault);
  }

  void set_fault()
  {
    RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Fault");
    state.store(InternalState::Fault);
    // One update, so that a concurrent TPDO never sends a half-changed statusword.
    std::scoped_lock<std::mutex> lock(w_mutex);
    status_word &=
      ~((1U << SW_Ready_To_Switch_On) | (1U << SW_Switched_On) | (1U << SW_Operation_enabled) |
        (1U << SW_Switch_on_disabled));
    status_word |= 1U << SW_Fault;
  }

  void on_not_ready_to_switch_on() { set_switch_on_disabled(); }

  void on_switch_on_disabled()
  {
    if (is_shutdown())
    {
      set_ready_to_switch_on();
    }
  }

  void on_ready_to_switch_on()
  {
    if (is_disable_voltage())
    {
      set_switch_on_disabled();
    }
    if (is_switch_on())
    {
      set_switch_on();
    }
    if (is_faul_reset())
    {
      set_ready_to_switch_on();
    }
  }

  void on_switched_on()
  {
    if (is_disable_voltage())
    {
      set_switch_on_disabled();
    }
    if (is_shutdown())
    {
      set_ready_to_switch_on();
    }
    if (is_enable_operation())
    {
      set_operation_enabled();
    }
  }

  void on_operation_enabled()
  {
    if (is_disable_voltage())
    {
      set_switch_on_disabled();
    }
    if (is_shutdown())
    {
      set_ready_to_switch_on();
    }
    if (is_switch_on())
    {
      set_switch_on();
    }
    if (is_quickstop())
    {
      set_quick_stop();
    }
    {
      std::scoped_lock<std::mutex> lock(w_mutex);
      is_relative.store(((control_word >> 6) & 1U) == 1U);
      is_halt.store(((control_word >> 8) & 1U) == 1U);
      is_new_set_point.store(((control_word >> 4) & 1U) == 1U);
    }
    if (state.load() != InternalState::Operation_Enable)
    {
      return;  // this controlword left Operation Enabled: start no mode loop
    }

    if (old_operation_mode.load() != operation_mode.load())
    {
      // Clear homing-related/ack bits on mode change so new targets are accepted
      clear_status_bit(SW_Operation_mode_specific0);
      clear_status_bit(SW_Target_reached);
      {
        std::scoped_lock<std::mutex> lock(w_mutex);
        (*this)[0x6041][0] = status_word;
        this->TpdoEvent(1);
      }
      if (profiled_position_mode.joinable())
      {
        RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined profiled_position_mode thread.");
        profiled_position_mode.join();
      }
      if (cyclic_position_mode.joinable())
      {
        RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined cyclic_position_mode thread.");
        cyclic_position_mode.join();
      }
      if (interpolated_position_mode.joinable())
      {
        RCLCPP_INFO(
          rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
        interpolated_position_mode.join();
      }
      if (homing_mode.joinable())
      {
        RCLCPP_INFO(
          rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
        homing_mode.join();
      }
      if (profiled_velocity_mode.joinable())
      {
        RCLCPP_INFO(
          rclcpp::get_logger("cia402_slave"), "Joined interpolated_position_mode thread.");
        profiled_velocity_mode.join();
      }
      if (cyclic_velocity_mode.joinable())
      {
        RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Joined cyclic_velocity_mode thread.");
        cyclic_velocity_mode.join();
      }
      old_operation_mode.store(operation_mode.load());
      switch (operation_mode.load())
      {
        case Cyclic_Synchronous_Position:
          start_sync_pos_mode();
          break;
        case Profiled_Position:
          start_profile_pos_mode();
          break;
        case Interpolated_Position:
          start_interpolated_pos_mode();
          break;
        case Homing:
          start_homing_mode();
          break;
        case Profiled_Velocity:
          start_profile_velocity_mode();
          break;
        case Cyclic_Synchronous_Velocity:
          start_sync_vel_mode();
          break;
        default:
          break;
      }
    }
  }

  void start_sync_pos_mode()
  {
    cyclic_position_mode = std::thread(std::bind(&CIA402MockSlave::run_cyclic_position_mode, this));
  }

  void start_sync_vel_mode()
  {
    cyclic_velocity_mode = std::thread(std::bind(&CIA402MockSlave::run_cyclic_velocity_mode, this));
  }

  void start_profile_pos_mode()
  {
    profiled_position_mode =
      std::thread(std::bind(&CIA402MockSlave::run_profiled_position_mode, this));
  }

  void start_interpolated_pos_mode()
  {
    interpolated_position_mode =
      std::thread(std::bind(&CIA402MockSlave::run_interpolated_position_mode, this));
  }

  void start_homing_mode()
  {
    homing_mode = std::thread(std::bind(&CIA402MockSlave::run_homing_mode, this));
  }

  void start_profile_velocity_mode()
  {
    profiled_velocity_mode =
      std::thread(std::bind(&CIA402MockSlave::run_profile_velocity_mode, this));
  }

  void on_quickstop_active()
  {
    if (is_enable_operation())
    {
      set_operation_enabled();
    }
    if (is_disable_voltage())
    {
      set_switch_on_disabled();
    }
  }

  bool is_shutdown()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((control_word >> CW_Fault_Reset) & 1U) == 0U;
    bool qs_set = ((control_word >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((control_word >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_unset = ((control_word >> CW_Switch_On) & 1U) == 0U;

    if (fr_unset && qs_set && ev_set && so_unset)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Shutdown.");
      return true;
    }
    return false;
  }

  bool is_disable_voltage()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((control_word >> CW_Fault_Reset) & 1U) == 0U;
    bool ev_unset = ((control_word >> CW_Enable_Voltage) & 1U) == 0U;

    if (fr_unset && ev_unset)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Disable Voltage.");
      return true;
    }
    return false;
  }

  bool is_switch_on()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((control_word >> CW_Fault_Reset) & 1U) == 0U;
    bool eo_unset = ((control_word >> CW_Enable_Operation) & 1U) == 0U;
    bool qs_set = ((control_word >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((control_word >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_set = ((control_word >> CW_Switch_On) & 1U) == 1U;
    if (fr_unset && eo_unset && qs_set && ev_set && so_set)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Switch On.");
      return true;
    }
    return false;
  }

  bool is_enable_operation()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((control_word >> CW_Fault_Reset) & 1U) == 0U;
    bool eo_set = ((control_word >> CW_Enable_Operation) & 1U) == 1U;
    bool qs_set = ((control_word >> CW_Quick_Stop) & 1U) == 1U;
    bool ev_set = ((control_word >> CW_Enable_Voltage) & 1U) == 1U;
    bool so_set = ((control_word >> CW_Switch_On) & 1U) == 1U;
    if (fr_unset && eo_set && qs_set && ev_set && so_set)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Enable Operation.");
      return true;
    }
    return false;
  }

  bool is_quickstop()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_unset = ((control_word >> CW_Fault_Reset) & 1U) == 0U;
    bool qs_unset = ((control_word >> CW_Quick_Stop) & 1U) == 0U;
    bool ev_set = ((control_word >> CW_Enable_Voltage) & 1U) == 1U;
    if (fr_unset && qs_unset && ev_set)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Quick Stop.");
      return true;
    }
    return false;
  }

  bool is_faul_reset()
  {
    std::scoped_lock<std::mutex> lock(w_mutex);
    bool fr_set = ((control_word >> CW_Fault_Reset) & 1U) == 1U;
    if (fr_set)
    {
      RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Received Fault Reset.");
      return true;
    }
    return false;
  }
  // This function gets called every time a value is written to the local object
  // dictionary by an SDO or RPDO.
  void OnWrite(uint16_t idx, uint8_t subidx) noexcept override
  {
    // System State
    if (idx == CiaRegister::ControlWord && subidx == 0)
    {
      {
        std::scoped_lock<std::mutex> lock(w_mutex);
        const uint16_t previous = control_word;
        control_word = (*this)[CiaRegister::ControlWord][0];
        fault_reset_edge =
          !((previous >> CW_Fault_Reset) & 1U) && ((control_word >> CW_Fault_Reset) & 1U);
      }
      set_new_status_word_and_state();
      {
        std::scoped_lock<std::mutex> lock(w_mutex);
        (*this)[CiaRegister::StatusWord][0] = status_word;
        this->TpdoEvent(1);
      }
    }
    // Operation Mode
    if (idx == CiaRegister::OperationMode && subidx == 0)
    {
      int8_t mode = (*this)[CiaRegister::OperationMode][0];
      switch (mode)
      {
        case No_Mode:
        case Profiled_Position:
        case Velocity:
        case Profiled_Velocity:
        case Profiled_Torque:
        case Reserved:
        case Homing:
        case Interpolated_Position:
        case Cyclic_Synchronous_Position:
        case Cyclic_Synchronous_Velocity:
        case Cyclic_Synchronous_Torque:
          operation_mode.store(mode);
          break;
        default:
          std::cout << "Error: Master tried to set unknown operation mode." << std::endl;
      }
      // RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Switched to mode %hhi.", mode);
      (*this)[CiaRegister::ModeOfOperationDisplay][0] = (int8_t)(mode);
      this->TpdoEvent(1);
    }
  }

public:
  /// Enter Fault as a drive error would; the mode loops stop. Call on the CANopen loop thread.
  void inject_fault()
  {
    RCLCPP_WARN(rclcpp::get_logger("cia402_slave"), "Injected fault");
    auto publish_status = [this]()
    {
      std::scoped_lock<std::mutex> lock(w_mutex);
      (*this)[CiaRegister::StatusWord][0] = status_word;
      this->TpdoEvent(1);
    };
    // CiA 402 transitions 13 and 14: Fault Reaction Active, then Fault. The fake stops at once,
    // so the reaction is over immediately; a SYNC-driven TPDO may only ever show Fault.
    set_fault_reaction_active();
    publish_status();
    {
      // Lely expects its node lock for Error(); a posted task does not hold it.
      std::scoped_lock<util::BasicLockable> node_lock(*this);
      this->Error(0x1000, 0x01);  // generic error: EMCY and 0x1001 bit 0 (CiA 301)
    }
    set_fault();
    publish_status();
  }
};

class DelayedBootSlave : public ros2_canopen::CIA402MockSlave
{
public:
  using ros2_canopen::CIA402MockSlave::CIA402MockSlave;

  void DelayedReset()
  {
    RCLCPP_WARN(rclcpp::get_logger("cia402_slave"), "Delaying CANopen Boot-Up Frame...");
    std::thread(
      [this]()
      {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        RCLCPP_INFO(rclcpp::get_logger("cia402_slave"), "Now sending Boot-Up frame...");
        this->canopen::BasicSlave::Reset();
      })
      .detach();
  }
};

class CIA402Slave : public BaseSlave
{
public:
  explicit CIA402Slave(const std::string & node_name, bool intra_process_comms = false)
  : BaseSlave(node_name, intra_process_comms)
  {
  }

  // Join here, not in ~BaseSlave: run() uses this class's members until it returns.
  ~CIA402Slave() override
  {
    if (run_thread.joinable())
    {
      run_thread.join();
    }
  }

  void run() override
  {
    io::IoGuard io_guard;
    io::Context ctx;
    io::Poll poll(ctx);
    ev::Loop loop(poll.get_poll());
    auto exec = loop.get_executor();
    io::Timer timer(poll, exec, CLOCK_MONOTONIC);
    io::CanController ctrl(can_interface_name_.c_str());
    io::CanChannel chan(poll, exec);
    chan.open(ctrl);

    auto sigset_ = lely::io::SignalSet(poll, exec);
    // Watch for Ctrl+C or process termination.
    sigset_.insert(SIGHUP);
    sigset_.insert(SIGINT);
    sigset_.insert(SIGTERM);

    sigset_.submit_wait(
      [&](int /*signo*/)
      {
        // If the signal is raised again, terminate immediately.
        sigset_.clear();

        // Perform a clean shutdown.
        ctx.shutdown();
      });

    DelayedBootSlave slave(timer, chan, slave_config_.c_str(), "", node_id_);
    slave.DelayedReset();
    {
      std::scoped_lock<std::mutex> lock(slave_mutex_);
      slave_ = &slave;
    }

    RCLCPP_INFO(this->get_logger(), "Created cia402 slave for node_id %i.", node_id_);

    // Lets tests exercise a master's fault handling; reset with the CiA 402 fault reset.
    // A member, so it lives as long as the node and the executor that spins it.
    inject_fault_service_ = this->create_service<std_srvs::srv::Trigger>(
      "~/inject_fault",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        auto applied = std::make_shared<std::atomic<bool>>(false);
        {
          std::scoped_lock<std::mutex> lock(slave_mutex_);
          if (slave_ == nullptr)
          {
            response->message = "CANopen event loop is not running";
            return;
          }
          // The slave is not thread-safe: run on the CANopen event loop.
          slave_->GetExecutor().post(
            [slave = slave_, applied]()
            {
              slave->inject_fault();
              applied->store(true);
            });
        }
        // Report success only once the fault is applied; a stopped loop never runs the task.
        for (int i = 0; i < 100 && !applied->load(); ++i)
        {
          std::this_thread::sleep_for(10ms);
        }
        response->success = applied->load();
      });

    // Loop::run() reports any errno a task left behind (e.g. ENOTTY from logging) as an error.
    std::error_code ec;
    loop.run(ec);
    if (ec) RCLCPP_DEBUG(this->get_logger(), "CANopen loop ended: %s", ec.message().c_str());
    {
      // The slave and its loop end with this function; later service calls must not reach them.
      std::scoped_lock<std::mutex> lock(slave_mutex_);
      slave_ = nullptr;
    }
    ctx.shutdown();
    RCLCPP_INFO(this->get_logger(), "Stopped CANopen Event Loop.");
    rclcpp::shutdown();
  }

private:
  std::mutex slave_mutex_;
  DelayedBootSlave * slave_ = nullptr;  // set while run() drives the CANopen event loop
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr inject_fault_service_;
};
}  // namespace ros2_canopen
#endif
