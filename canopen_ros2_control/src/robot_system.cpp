// Copyright (c) 2023, Fraunhofer IPA
// Copyright (c) 2022, StoglRobotics
// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "canopen_ros2_control/robot_system.hpp"
#include <hardware_interface/lexical_casts.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <stdexcept>
#include <string>
#include "canopen_ros2_control/canopen_system.hpp"

using namespace canopen_ros2_control;

// auto robot_system_logger = rclcpp::get_logger("robot_system_interface");

hardware_interface::CallbackReturn RobotSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }
  robot_system_logger = rclcpp::get_logger(info_.name + "_interface");
  RCLCPP_INFO(robot_system_logger, "Registering hardware interface '%s'", info_.name.c_str());

  // Check bus config is specified.
  if (info_.hardware_parameters.find("bus_config") == info_.hardware_parameters.end())
  {
    RCLCPP_ERROR(
      robot_system_logger, "No bus_config parameter provided for '%s' hardware interface.",
      info_.name.c_str());
    return CallbackReturn::ERROR;
  }
  bus_config_ = info_.hardware_parameters["bus_config"];
  RCLCPP_INFO(
    robot_system_logger, "'%s' has bus config: '%s'", info_.name.c_str(), bus_config_.c_str());

  // Check master config is specified.
  if (info_.hardware_parameters.find("master_config") == info_.hardware_parameters.end())
  {
    RCLCPP_ERROR(
      robot_system_logger, "No master_config parameter provided for '%s' hardware interface.",
      info_.name.c_str());
    return CallbackReturn::ERROR;
  }
  master_config_ = info_.hardware_parameters["master_config"];
  RCLCPP_INFO(
    robot_system_logger, "'%s' has master config: '%s'", info_.name.c_str(),
    master_config_.c_str());

  // Check master bin is specified.
  if (info_.hardware_parameters.find("master_bin") != info_.hardware_parameters.end())
  {
    master_bin_ = info_.hardware_parameters["master_bin"];
    if (master_bin_ == "\"\"")
    {
      master_bin_ = "";
    }
    RCLCPP_INFO(
      robot_system_logger, "'%s' has master bin: '%s'", info_.name.c_str(), master_bin_.c_str());
  }
  else
  {
    master_bin_ = "";
  }

  // Check can_interface_name is specified.
  if (info_.hardware_parameters.find("can_interface_name") == info_.hardware_parameters.end())
  {
    RCLCPP_ERROR(
      robot_system_logger, "No can_interface_name parameter provided for '%s' hardware interface.",
      info_.name.c_str());
    return CallbackReturn::ERROR;
  }
  can_interface_ = info_.hardware_parameters["can_interface_name"];
  RCLCPP_INFO(
    robot_system_logger, "'%s' has can interface: '%s'", info_.name.c_str(),
    can_interface_.c_str());

  const auto param = info_.hardware_parameters.find("deactivate_on_heartbeat_timeout");
  try
  {
    deactivate_on_heartbeat_timeout_ =
      param != info_.hardware_parameters.end() && hardware_interface::parse_bool(param->second);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(robot_system_logger, "deactivate_on_heartbeat_timeout: %s", e.what());
    return CallbackReturn::ERROR;
  }

  ros2_canopen::ConfigurationManager config(bus_config_);
  config.init_config();

  // Load joint data
  for (auto joint : info_.joints)
  {
    auto device_name = joint.parameters.find("device_name");
    if (device_name == joint.parameters.end() || device_name->second.empty())
    {
      RCLCPP_ERROR(
        robot_system_logger, "No device_name parameter provided for joint '%s'.",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    auto driver_entry = config.get_entry<std::string>(device_name->second, "driver");
    if (!driver_entry.has_value())
    {
      RCLCPP_ERROR(
        robot_system_logger,
        "Cannot read a valid 'driver' entry for device '%s' of joint '%s' in bus config '%s'.",
        device_name->second.c_str(), joint.name.c_str(), bus_config_.c_str());
      return CallbackReturn::ERROR;
    }

    auto driver_type = driver_entry.value();
    if (driver_type == "ros2_canopen::Cia402Driver")
    {
      auto data = Cia402Data();
      if (!data.init_data(joint, config.dump_device(device_name->second)))
      {
        return CallbackReturn::ERROR;
      }
      robot_motor_data_.push_back(data);
    }
    else
    {
      RCLCPP_ERROR(
        robot_system_logger, "Driver type '%s' not supported for joint '%s'", driver_type.c_str(),
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  executor_ =
    std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);
  device_container_ = std::make_shared<ros2_canopen::DeviceContainer>(executor_);
  executor_->add_node(device_container_);

  spin_thread_ = std::make_unique<std::thread>(&RobotSystem::spin, this);
  // cancel() is lost if it comes before spin(): clean() would then wait for the thread forever.
  while (rclcpp::ok() && !executor_->is_spinning())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // An exception here would terminate the controller_manager. Fail the transition
  // instead, so configure can be retried.
  try
  {
    initDeviceContainer();
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(robot_system_logger, "Initialisation failed: %s", e.what());
    clean();
    return CallbackReturn::ERROR;
  }
  catch (...)
  {
    RCLCPP_ERROR(robot_system_logger, "Initialisation failed with an unknown exception");
    clean();
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RobotSystem::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  // Refuse while a device is gone, so activation can simply be retried.
  const auto lost = deactivate_on_heartbeat_timeout_
                      ? nodes_without_heartbeat(device_container_->get_registered_drivers())
                      : std::string();
  if (!lost.empty())
  {
    if (lost != last_refused_nodes_)
    {
      RCLCPP_WARN(
        robot_system_logger, "Not activating: no heartbeat from node(s) [%s].", lost.c_str());
    }
    last_refused_nodes_ = lost;
    return CallbackReturn::FAILURE;
  }
  last_refused_nodes_.clear();
  for (auto & data : robot_motor_data_)
  {
    if (!data.driver->init_motor(data.channel))
    {
      RCLCPP_ERROR(robot_system_logger, "Failed to activate '%s'", data.joint_name.c_str());
      return CallbackReturn::FAILURE;
    }
  }
  return CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RobotSystem::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  // Halt every drive, even if halting an earlier one failed.
  bool halted = true;
  for (auto & data : robot_motor_data_)
  {
    if (!data.driver)
    {
      RCLCPP_ERROR(robot_system_logger, "No driver for '%s'", data.joint_name.c_str());
      halted = false;
      continue;
    }
    if (data.driver->halt_motor(data.channel))
    {
      continue;
    }
    // halt_motor() refuses a drive in Fault; its own fault reaction stops it.
    const auto state = data.driver->get_state(data.channel);
    if (
      state == ros2_canopen::State402::Fault ||
      state == ros2_canopen::State402::Fault_Reaction_Active)
    {
      RCLCPP_WARN(robot_system_logger, "'%s' is in fault, not halted", data.joint_name.c_str());
      continue;
    }
    RCLCPP_ERROR(robot_system_logger, "Failed to deactivate '%s'", data.joint_name.c_str());
    halted = false;
  }
  return halted ? CallbackReturn::SUCCESS : CallbackReturn::FAILURE;
}
hardware_interface::CallbackReturn RobotSystem::on_cleanup(
  const rclcpp_lifecycle::State & previous_state)
{
  clean();
  return CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn RobotSystem::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  clean();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::InterfaceDescription>
RobotSystem::export_unlisted_state_interface_descriptions()
{
  state_bindings_.clear();

  // Iterate over joints in xacro
  for (canopen_ros2_control::Cia402Data & data : robot_motor_data_)
  {
    data.export_state_interface(state_bindings_);
  }
  return unlisted_descriptions(state_bindings_, joint_state_interfaces_);
}

std::vector<hardware_interface::InterfaceDescription>
RobotSystem::export_unlisted_command_interface_descriptions()
{
  command_bindings_.clear();

  // Iterate over joints in xacro
  for (canopen_ros2_control::Cia402Data & data : robot_motor_data_)
  {
    data.export_command_interface(command_bindings_);
  }
  return unlisted_descriptions(command_bindings_, joint_command_interfaces_);
}

hardware_interface::return_type RobotSystem::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // Iterate over joints
  for (canopen_ros2_control::Cia402Data & data : robot_motor_data_)
  {
    data.read_state();
  }
  for (const auto & binding : state_bindings_)
  {
    set_state(binding.description.get_name(), *binding.value);
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  for (const auto & binding : command_bindings_)
  {
    *binding.value = get_command(binding.description.get_name());
  }
  // A device whose heartbeat timed out cannot be commanded. DEACTIVATE makes the
  // controller_manager stop the controllers using this system and move it to inactive.
  const auto lost = deactivate_on_heartbeat_timeout_
                      ? nodes_without_heartbeat(device_container_->get_registered_drivers())
                      : std::string();
  if (!lost.empty())
  {
    RCLCPP_ERROR(
      robot_system_logger, "No heartbeat from node(s) [%s], deactivating.", lost.c_str());
    return hardware_interface::return_type::DEACTIVATE;
  }
  for (canopen_ros2_control::Cia402Data & data : robot_motor_data_)
  {
    data.write_target();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  // register interfaces to start per device
  for (auto interface : start_interfaces)
  {
    auto it = std::find_if(
      robot_motor_data_.begin(), robot_motor_data_.end(),
      [interface](Cia402Data & data)
      {
        return std::find(data.interfaces.begin(), data.interfaces.end(), interface) !=
               data.interfaces.end();
      });
    if (it != robot_motor_data_.end())
    {
      it->interfaces_to_start.push_back(interface);
    }
  }

  // register interfaces to stop per device
  for (auto interface : stop_interfaces)
  {
    auto it = std::find_if(
      robot_motor_data_.begin(), robot_motor_data_.end(),
      [interface](Cia402Data & data)
      {
        return std::find(data.interfaces.begin(), data.interfaces.end(), interface) !=
               data.interfaces.end();
      });
    if (it != robot_motor_data_.end())
    {
      it->interfaces_to_stop.push_back(interface);
    }
  }

  // perform switching
  for (auto & data : robot_motor_data_)
  {
    if (!data.perform_switch())
    {
      for (auto & other : robot_motor_data_) other.interfaces_to_start.clear();
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

void RobotSystem::initDeviceContainer()
{
  // Init device container
  device_container_->init(
    this->can_interface_, this->master_config_, this->bus_config_, this->master_bin_);

  // Get all registered drivers.
  auto drivers = device_container_->get_registered_drivers();

  // Iterate over all drivers and allocate them to the correct joint.
  for (auto & data : robot_motor_data_)
  {
    // Find correct driver for joint via node id.
    auto driver = std::find_if(
      drivers.begin(), drivers.end(),
      [&data](const std::pair<int, std::shared_ptr<ros2_canopen::CanopenDriverInterface>> & driver)
      { return driver.first == data.node_id; });

    // read()/write() dereference data.driver; fail configure instead of crashing later.
    if (
      driver == drivers.end() ||
      device_container_->get_driver_type(driver->first) != "ros2_canopen::Cia402Driver")
    {
      throw std::runtime_error(
        "No Cia402Driver for joint '" + data.joint_name + "' with node id " +
        std::to_string(data.node_id));
    }
    data.driver = std::static_pointer_cast<ros2_canopen::Cia402Driver>(driver->second);
  }
  RCLCPP_INFO(device_container_->get_logger(), "Initialisation successful.");
}

void RobotSystem::spin()
{
  executor_->spin();
  executor_->remove_node(device_container_);
  RCLCPP_INFO(device_container_->get_logger(), "Stopped spinning RobotSystem ROS2 executor");
}

void RobotSystem::clean()
{
  // May run more than once (failed configure, cleanup, shutdown).
  if (executor_)
  {
    executor_->cancel();
  }
  if (spin_thread_ && spin_thread_->joinable())
  {
    spin_thread_->join();
  }

  device_container_.reset();
  executor_.reset();

  spin_thread_.reset();

  // Keep robot_motor_data_: it is filled in on_init() and backs the exported
  // interfaces. Only drop the drivers, they belong to the device container.
  for (auto & data : robot_motor_data_)
  {
    data.driver.reset();
  }
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(canopen_ros2_control::RobotSystem, hardware_interface::SystemInterface)
