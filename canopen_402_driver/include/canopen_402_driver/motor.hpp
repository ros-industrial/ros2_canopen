//    Copyright 2023 Christoph Hellmann Santos
//    Copyright 2014-2022 Authors of ros_canopen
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

#ifndef MOTOR_HPP
#define MOTOR_HPP

#include <algorithm>
#include <atomic>
#include <bitset>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <limits>
#include <mutex>
#include <thread>
#include "rclcpp/rclcpp.hpp"

#include "canopen_402_driver/default_homing_mode.hpp"
#include "canopen_402_driver/mode_forward_helper.hpp"
#include "canopen_402_driver/profiled_position_mode.hpp"
#include "canopen_base_driver/diagnostic_collector.hpp"
#include "canopen_base_driver/lely_driver_bridge.hpp"

namespace ros2_canopen
{

typedef ModeForwardHelper<MotorBase::Profiled_Velocity, int32_t, 0x60FF, 0, 0> ProfiledVelocityMode;
typedef ModeForwardHelper<MotorBase::Profiled_Torque, int16_t, 0x6071, 0, 0> ProfiledTorqueMode;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Position, int32_t, 0x607A, 0, 0>
  CyclicSynchronousPositionMode;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Velocity, int32_t, 0x60FF, 0, 0>
  CyclicSynchronousVelocityMode;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Torque, int16_t, 0x6071, 0, 0>
  CyclicSynchronousTorqueMode;
typedef ModeForwardHelper<
  MotorBase::Velocity, int16_t, 0x6042, 0,
  (1 << Command402::CW_Operation_mode_specific0) | (1 << Command402::CW_Operation_mode_specific1) |
    (1 << Command402::CW_Operation_mode_specific2)>
  VelocityMode;
typedef ModeForwardHelper<
  MotorBase::Interpolated_Position, int32_t, 0x60C1, 0x01,
  (1 << Command402::CW_Operation_mode_specific0)>
  InterpolatedPositionMode;

class Motor402 : public MotorBase
{
public:
  Motor402(
    std::shared_ptr<LelyDriverBridge> driver, ros2_canopen::State402::InternalState switching_state,
    int homing_timeout_seconds, uint8_t channel = 0)
  : MotorBase(),
    switching_state_(switching_state),
    monitor_mode_(true),
    state_switch_timeout_(5),
    homing_timeout_seconds_(homing_timeout_seconds),
    channel_(channel),
    effort_support_state_(-1)
  {
    this->driver = driver;
    // Calculate channel offset according to CiA 402-2: base_index + (channel * 0x800)
    channel_offset_ = channel * 0x800;
  }

  /**
   * @brief Get channel-specific object dictionary index
   *
   * According to CiA 402-2, multi-axis devices use offset indices:
   * - Channel 0: 0x6000-0x67FF (standard, no offset)
   * - Channel 1: 0x6800-0x6FFF (offset +0x800)
   * - Channel 2: 0x7000-0x77FF (offset +0x1000)
   * - etc.
   *
   * @param base_index The base object dictionary index
   * @return The channel-specific index
   */
  uint16_t get_channel_index(uint16_t base_index) const { return base_index + channel_offset_; }

  uint8_t get_channel() const { return channel_; }

  virtual bool setTarget(double val);
  virtual bool enterModeAndWait(uint16_t mode);
  virtual bool isModeSupported(uint16_t mode);
  virtual uint16_t getMode();
  bool readState();

  /**
   * @brief Updates the device diagnostic information
   *
   * This function updates the diagnostic information of the device by updating the diagnostic
   * status message
   * @ref diagnostic_status_ and publishing it.
   */
  void handleDiag();
  /**
   * @brief Initialise the drive
   *
   * This function initialises the drive. This means, it first
   * attempts to bring the device to operational state (CIA402)
   * and then executes the chosen homing method.
   *
   */
  bool handleInit();
  /**
   * @brief Read objects of the drive
   *
   * This function should be called regularly. It reads the status word
   * from the device and translates it into the devices state.
   *
   */
  void handleRead();
  /**
   * @brief Writes objects to the drive
   *
   * This function should be called regularly. It writes the new command
   * word to the drive
   *
   */
  void handleWrite();
  /**
   * @brief Shutdowns the drive
   *
   * This function shuts down the drive by bringing it into
   * SwitchOn disabled state.
   *
   */
  bool handleShutdown();
  /**
   * @brief Executes a quickstop
   *
   * The function executes a quickstop.
   *
   */
  bool handleHalt();

  /**
   * @brief Recovers the device from fault
   *
   * This function tries to reset faults and
   * put the device back to operational state.
   *
   */
  bool handleRecover();

  /**
   * @brief Enable the drive
   *
   * This function enables the drive. This means it attempts
   * to bring the device to operational state (CIA402), and does nothing else.
   *
   */
  bool handleEnable();
  /**
   * @brief Disable the drive
   *
   * This function disables the drive. This means it attempts to bring the
   * device to switched on state (CIA402): operation is disabled, the power
   * stage stays switched on. A drive below Switched On (Switch On Disabled,
   * Ready To Switch On) is already disabled and stays there. From Quick Stop
   * Active, which has no transition to Switched On, it waits for standstill and
   * switches the voltage off (transition 12, Switch On Disabled). Standstill
   * means that statusword bit 10 is set and the velocity actual value (0x606C)
   * is zero or has changed its sign since the call began. If the drive does not
   * show that within 5 s, for example because it never sets bit 10 after a quick
   * stop or the noise of 0x606C stays on one side of zero, or if 0x606C cannot be
   * read, the call fails and the drive stays in Quick Stop Active. A TPDO-mapped
   * 0x606C must be sent cyclically: the driver trusts the last value, 0 if none
   * ever arrived.
   */
  bool handleDisable();

  /**
   * @brief Register a new operation mode for the drive
   *
   * This function will register an operation mode for the drive.
   * It will check if the mode is supported by the drive by reading
   * 0x6508 object.
   *
   * @tparam T
   * @tparam Args
   * @param mode
   * @param args
   * @return true
   * @return false
   */
  template <typename T, typename... Args>
  bool registerMode(uint16_t mode, Args &&... args)
  {
    return mode_allocators_
      .insert(std::make_pair(
        mode,
        [args..., mode, this]()
        {
          if (isModeSupportedByDevice(mode)) registerMode(mode, ModeSharedPtr(new T(args...)));
        }))
      .second;
  }

  /**
   * @brief Tries to register the standard operation modes defined in cia402
   *
   */
  virtual void registerDefaultModes()
  {
    // Pass channel_offset_ to all mode constructors for multi-axis support
    registerMode<ProfiledPositionMode>(MotorBase::Profiled_Position, driver, channel_offset_);
    registerMode<VelocityMode>(MotorBase::Velocity, driver, channel_offset_);
    registerMode<ProfiledVelocityMode>(MotorBase::Profiled_Velocity, driver, channel_offset_);
    registerMode<ProfiledTorqueMode>(MotorBase::Profiled_Torque, driver, channel_offset_);
    registerMode<DefaultHomingMode>(
      MotorBase::Homing, driver, homing_timeout_seconds_, channel_offset_);
    registerMode<InterpolatedPositionMode>(
      MotorBase::Interpolated_Position, driver, channel_offset_);
    registerMode<CyclicSynchronousPositionMode>(
      MotorBase::Cyclic_Synchronous_Position, driver, channel_offset_);
    registerMode<CyclicSynchronousVelocityMode>(
      MotorBase::Cyclic_Synchronous_Velocity, driver, channel_offset_);
    registerMode<CyclicSynchronousTorqueMode>(
      MotorBase::Cyclic_Synchronous_Torque, driver, channel_offset_);
  }

  double get_effort() const
  {
    auto idx = get_channel_index(0x6077);
    auto state = effort_support_state_.load();
    if (state <= 0)
    {
      if (state == 0)
      {
        return 0.0;
      }
      if (!this->driver->has_object(idx, 0))
      {
        effort_support_state_.store(0);
        RCLCPP_WARN(
          rclcpp::get_logger("canopen_402_driver"),
          "Effort interface disabled: object 0x6077:00 not found in EDS/OD.");
        return 0.0;
      }
      // Effort is read every control cycle, so only support it when it arrives by TPDO.
      // Polling it via SDO would block the read loop for up to sdo_timeout per cycle.
      if (!this->driver->is_tpdo_mapped(idx, 0))
      {
        effort_support_state_.store(0);
        RCLCPP_WARN(
          rclcpp::get_logger("canopen_402_driver"),
          "Effort interface disabled: object 0x6077:00 is not mapped into a TPDO.");
        return 0.0;
      }
      effort_support_state_.store(1);
    }
    return (double)this->driver->universal_get_value<int16_t>(idx, 0);
  }
  double get_speed() const
  {
    return (double)this->driver->universal_get_value<int32_t>(get_channel_index(0x606C), 0);
  }

  double get_position() const
  {
    return (double)this->driver->universal_get_value<int32_t>(get_channel_index(0x6064), 0);
  }

  void set_diagnostic_status_msgs(std::shared_ptr<DiagnosticsCollector> status, bool enable)
  {
    this->enable_diagnostics_.store(enable);
    this->diag_collector_ = status;
  }

  /**
   * @brief Override the supported drive modes (object 0x6502) reported by the device.
   *
   * Some drives do not answer SDO uploads of 0x6502 or report a value that does not
   * match their actual capabilities. When an override is set, the device is not queried
   * and the given bitmask is used instead. Must be called before the modes are registered.
   *
   * @param supported_drive_modes Bitmask in 0x6502 format (bit n set means mode n+1 is supported)
   */
  void set_supported_drive_modes(uint32_t supported_drive_modes)
  {
    supported_drive_modes_.store(supported_drive_modes);
  }

  /**
   * @brief Release CW_Halt in Operation Enabled even if the active mode has no target.
   *
   * By default the halt bit stays set until the selected mode has received a target.
   * Some drives refuse to change their mode of operation while the halt bit is set,
   * which makes the mode switch time out before a target can ever be sent.
   * Enabling this works around such drives. Note that the drive will then act on the
   * target value that is currently stored in its object dictionary.
   *
   * @param release_halt true to release the halt bit without a target
   */
  void set_release_halt_without_target(bool release_halt)
  {
    release_halt_without_target_ = release_halt;
  }

private:
  virtual bool isModeSupportedByDevice(uint16_t mode);
  void registerMode(uint16_t id, const ModeSharedPtr & m);

  ModeSharedPtr allocMode(uint16_t mode);

  bool switchMode(uint16_t mode);
  bool switchState(const State402::InternalState & target);

  std::atomic<uint16_t> status_word_{0};
  // 0 = Disable Voltage: the poll timer sends it before handleInit() sets a command.
  uint16_t control_word_ = 0;
  std::mutex cw_mutex_;
  std::atomic<bool> start_fault_reset_{false};
  std::atomic<State402::InternalState> target_state_{State402::Unknown};

  State402 state_handler_;

  std::mutex map_mutex_;
  std::unordered_map<uint16_t, ModeSharedPtr> modes_;
  typedef std::function<void()> AllocFuncType;
  std::unordered_map<uint16_t, AllocFuncType> mode_allocators_;

  ModeSharedPtr selected_mode_;
  uint16_t mode_id_ = 0;
  std::condition_variable mode_cond_;
  std::mutex mode_mutex_;
  const State402::InternalState switching_state_;
  const bool monitor_mode_;
  const std::chrono::seconds state_switch_timeout_;
  const int homing_timeout_seconds_;
  bool release_halt_without_target_ = false;

  std::shared_ptr<LelyDriverBridge> driver;

  // Channel support for multi-axis devices (CiA 402-2)
  const uint8_t channel_;
  uint16_t channel_offset_;

  // Base object dictionary indices (will be offset by channel_offset_)
  const uint16_t status_word_entry_index = 0x6041;
  const uint16_t control_word_entry_index = 0x6040;
  const uint16_t op_mode_display_index = 0x6061;
  const uint16_t op_mode_index = 0x6060;
  const uint16_t supported_drive_modes_index = 0x6502;
  // 0x6502 bitmask from the bus config override, or -1 to read it from the device.
  std::atomic<int64_t> supported_drive_modes_{-1};

  // Diagnostic components
  std::atomic<bool> enable_diagnostics_{false};
  std::shared_ptr<DiagnosticsCollector> diag_collector_;

  // -1 unknown, 0 missing, 1 present
  mutable std::atomic<int> effort_support_state_;
};

}  // namespace ros2_canopen

#endif
