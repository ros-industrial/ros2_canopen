// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \date    2022-06-29
 *
 */
//----------------------------------------------------------------------

#include "canopen_ros2_control/canopen_system.hpp"

#include <limits>
#include <vector>
#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
auto const kLogger = rclcpp::get_logger("CanopenSystem");
}

namespace canopen_ros2_control
{

CanopenSystem::CanopenSystem() {}

void CanopenSystem::clean()
{
  // May run more than once (failed configure, cleanup, destructor).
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
}

CanopenSystem::~CanopenSystem() { clean(); }

hardware_interface::CallbackReturn CanopenSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(kLogger, "bus_config: '%s'", info_.hardware_parameters["bus_config"].c_str());
  RCLCPP_INFO(kLogger, "master_config: '%s'", info_.hardware_parameters["master_config"].c_str());
  RCLCPP_INFO(
    kLogger, "can_interface_name: '%s'", info_.hardware_parameters["can_interface_name"].c_str());
  RCLCPP_INFO(kLogger, "master_bin: '%s'", info_.hardware_parameters["master_bin"].c_str());

  const auto param = info_.hardware_parameters.find("deactivate_on_heartbeat_timeout");
  try
  {
    deactivate_on_heartbeat_timeout_ =
      param != info_.hardware_parameters.end() && hardware_interface::parse_bool(param->second);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(kLogger, "deactivate_on_heartbeat_timeout: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CanopenSystem::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  device_container_ = std::make_shared<ros2_canopen::DeviceContainer>(executor_);
  executor_->add_node(device_container_);

  // threads
  spin_thread_ = std::make_unique<std::thread>(&CanopenSystem::spin, this);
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
    RCLCPP_ERROR(kLogger, "Initialisation failed: %s", e.what());
    clean();
    return CallbackReturn::ERROR;
  }
  catch (...)
  {
    RCLCPP_ERROR(kLogger, "Initialisation failed with an unknown exception");
    clean();
    return CallbackReturn::ERROR;
  }
  publish_commands();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CanopenSystem::on_cleanup(
  const rclcpp_lifecycle::State & previous_state)
{
  clean();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CanopenSystem::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  clean();
  return CallbackReturn::SUCCESS;
}

void CanopenSystem::spin()
{
  executor_->spin();
  executor_->remove_node(device_container_);

  RCLCPP_INFO(kLogger, "Exiting spin thread...");
}

void CanopenSystem::initDeviceContainer()
{
  std::string tmp_master_bin = (info_.hardware_parameters["master_bin"] == "\"\"")
                                 ? ""
                                 : info_.hardware_parameters["master_bin"];

  device_container_->init(
    info_.hardware_parameters["can_interface_name"], info_.hardware_parameters["master_config"],
    info_.hardware_parameters["bus_config"], tmp_master_bin);
  RCLCPP_INFO(kLogger, "Number of registered drivers: '%zu'", device_container_->count_drivers());
  for (const auto & [node_id, driver] : device_container_->get_registered_drivers())
  {
    auto proxy_driver = std::static_pointer_cast<ros2_canopen::ProxyDriver>(driver);
    // initialize canopen data it not existing
    if (canopen_data_.find(node_id) == canopen_data_.end())
    {
      canopen_data_[node_id] = CanopenNodeData();
    }

    auto nmt_state_cb = [&](canopen::NmtState nmt_state, uint8_t id)
    { canopen_data_[id].nmt_state.set_state(nmt_state); };
    // register callback
    proxy_driver->register_nmt_state_cb(nmt_state_cb);

    auto rpdo_cb = [&](ros2_canopen::COData data, uint8_t id)
    { canopen_data_[id].set_rpdo_data(data); };
    // register callback
    proxy_driver->register_rpdo_cb(rpdo_cb);

    auto emcy_cb = [&](ros2_canopen::COEmcy data, uint8_t id) { on_emcy(data, id); };
    // register callback
    proxy_driver->register_emcy_cb(emcy_cb);

    RCLCPP_INFO(
      kLogger, "\nRegistered driver:\n    name: '%s'\n    node_id: '0x%X'",  //
      driver->get_node_base_interface()->get_name(), node_id);
  }

  RCLCPP_INFO(device_container_->get_logger(), "Initialisation successful.");
}

void CanopenSystem::on_emcy(const ros2_canopen::COEmcy & emcy, uint8_t node_id)
{
  canopen_data_[node_id].emcy_data.set_emcy(emcy);
  // logged once per EMCY, not in every read(): a drive can stay in fault for a long time
  if (emcy.eec != 0)
  {
    RCLCPP_ERROR(
      kLogger,
      "NodeID: 0x%X; Error code: %X; Error register: %X; Manufacturer error code: [%X, %X, %X, "
      "%X, %X];",
      node_id, emcy.eec, emcy.er, emcy.msef[0], emcy.msef[1], emcy.msef[2], emcy.msef[3],
      emcy.msef[4]);
  }
}

std::vector<InterfaceBinding> CanopenSystem::export_state_bindings()
{
  std::vector<InterfaceBinding> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    if (info_.joints[i].parameters.find("node_id") == info_.joints[i].parameters.end())
    {
      // skip adding canopen interfaces
      continue;
    }
    const uint8_t node_id = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["node_id"]));
    //      RCLCPP_INFO(kLogger, "node id on export state interface for joint: '%s' is '%s'",
    //      info_.joints[i].name.c_str(), info_.joints[i].parameters["node_id"].c_str());

    // rpdo index
    state_interfaces.emplace_back(
      info_.joints[i].name, "rpdo/index", &canopen_data_[node_id].rpdo_data.index);

    state_interfaces.emplace_back(
      info_.joints[i].name, "rpdo/subindex", &canopen_data_[node_id].rpdo_data.subindex);

    state_interfaces.emplace_back(
      info_.joints[i].name, "rpdo/data", &canopen_data_[node_id].rpdo_data.data);

    state_interfaces.emplace_back(
      info_.joints[i].name, "nmt/state", &canopen_data_[node_id].nmt_state.state);

    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/error_code", &canopen_data_[node_id].emcy_data.error_code);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/error_register",
      &canopen_data_[node_id].emcy_data.error_register);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/manufacturer_error_code1",
      &canopen_data_[node_id].emcy_data.manufacturer_error_code1);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/manufacturer_error_code2",
      &canopen_data_[node_id].emcy_data.manufacturer_error_code2);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/manufacturer_error_code3",
      &canopen_data_[node_id].emcy_data.manufacturer_error_code3);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/manufacturer_error_code4",
      &canopen_data_[node_id].emcy_data.manufacturer_error_code4);
    state_interfaces.emplace_back(
      info_.joints[i].name, "emcy/manufacturer_error_code5",
      &canopen_data_[node_id].emcy_data.manufacturer_error_code5);
  }

  return state_interfaces;
}

std::vector<InterfaceBinding> CanopenSystem::export_command_bindings()
{
  std::vector<InterfaceBinding> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++)
  {
    if (info_.joints[i].parameters.find("node_id") == info_.joints[i].parameters.end())
    {
      // skip adding canopen interfaces
      continue;
    }

    const uint8_t node_id = static_cast<uint8_t>(std::stoi(info_.joints[i].parameters["node_id"]));

    command_interfaces.emplace_back(
      info_.joints[i].name, "tpdo/index", &canopen_data_[node_id].tpdo_data.index);

    command_interfaces.emplace_back(
      info_.joints[i].name, "tpdo/subindex", &canopen_data_[node_id].tpdo_data.subindex);

    command_interfaces.emplace_back(
      info_.joints[i].name, "tpdo/data", &canopen_data_[node_id].tpdo_data.data);

    command_interfaces.emplace_back(
      info_.joints[i].name, "tpdo/ons", &canopen_data_[node_id].tpdo_data.one_shot);

    command_interfaces.emplace_back(
      info_.joints[i].name, "nmt/reset", &canopen_data_[node_id].nmt_state.reset_ons);
    command_interfaces.emplace_back(
      info_.joints[i].name, "nmt/reset_fbk", &canopen_data_[node_id].nmt_state.reset_fbk);

    command_interfaces.emplace_back(
      info_.joints[i].name, "nmt/start", &canopen_data_[node_id].nmt_state.start_ons);
    command_interfaces.emplace_back(
      info_.joints[i].name, "nmt/start_fbk", &canopen_data_[node_id].nmt_state.start_fbk);
  }

  return command_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
CanopenSystem::export_unlisted_state_interface_descriptions()
{
  state_bindings_ = export_state_bindings();
  return unlisted_descriptions(state_bindings_, joint_state_interfaces_);
}

std::vector<hardware_interface::InterfaceDescription>
CanopenSystem::export_unlisted_command_interface_descriptions()
{
  command_bindings_ = export_command_bindings();
  return unlisted_descriptions(command_bindings_, joint_command_interfaces_);
}

void CanopenSystem::publish_states()
{
  for (const auto & binding : state_bindings_)
  {
    set_state(binding.description.get_name(), *binding.value);
  }
}

// Applies only commands set since the last cycle: joints on the same node share its nmt/* and
// tpdo/* values, so an unchanged command of one joint must not overwrite a new command of another.
// publish_commands() keeps all handles of a shared value in sync, so for other values this is the
// same as copying every command.
void CanopenSystem::fetch_commands()
{
  for (auto & binding : command_bindings_)
  {
    const double previous = binding.fetched;
    binding.fetched = get_command(binding.description.get_name());
    if (!InterfaceBinding::same(binding.fetched, previous))
    {
      *binding.value = binding.fetched;
    }
  }
}

// write back one-shot resets and feedback values produced by write(); unchanged values are skipped
// so a command a controller service sets meanwhile is not overwritten with the stale fetched one.
// Reverse order writes each *_fbk (exported right after its command) before the command's reset:
// the controller services read the feedback as soon as they see the command reset.
void CanopenSystem::publish_commands()
{
  for (auto it = command_bindings_.rbegin(); it != command_bindings_.rend(); ++it)
  {
    if (it->changed())
    {
      set_command(it->description.get_name(), *it->value);
      it->fetched = *it->value;
    }
  }
}

hardware_interface::CallbackReturn CanopenSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Refuse while a device is gone, so activation can simply be retried.
  const auto lost = deactivate_on_heartbeat_timeout_
                      ? nodes_without_heartbeat(device_container_->get_registered_drivers())
                      : std::string();
  if (!lost.empty())
  {
    if (lost != last_refused_nodes_)
    {
      RCLCPP_WARN(kLogger, "Not activating: no heartbeat from node(s) [%s].", lost.c_str());
    }
    last_refused_nodes_ = lost;
    return CallbackReturn::FAILURE;
  }
  last_refused_nodes_.clear();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CanopenSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // TODO(anyone): prepare the robot to stop receiving commands

  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type CanopenSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // TODO(anyone): read robot states

  // nmt state is set via Ros2ControlNmtState::set_state within nmt_state_cb

  // rpdo has a queue of messages, we read the latest one

  publish_states();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CanopenSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // TODO(anyone): write robot's commands'
  fetch_commands();
  auto drivers = device_container_->get_registered_drivers();

  // A device whose heartbeat timed out cannot be commanded. DEACTIVATE makes the
  // controller_manager stop the controllers using this system and move it to inactive.
  const auto lost =
    deactivate_on_heartbeat_timeout_ ? nodes_without_heartbeat(drivers) : std::string();
  if (!lost.empty())
  {
    RCLCPP_ERROR(kLogger, "No heartbeat from node(s) [%s], deactivating.", lost.c_str());
    return hardware_interface::return_type::DEACTIVATE;
  }

  for (auto it = canopen_data_.begin(); it != canopen_data_.end(); ++it)
  {
    if (drivers.find(it->first) == drivers.end())
    {
      // this is expected for NodeID 0x00 - why do we have it at all?
      RCLCPP_DEBUG(kLogger, "Driver for NodeID 0x%X not found. Skipping...", it->first);
      continue;
    }
    auto proxy_driver = std::static_pointer_cast<ros2_canopen::ProxyDriver>(drivers[it->first]);

    // reset node nmt
    if (it->second.nmt_state.reset_command())
    {
      it->second.nmt_state.reset_fbk = static_cast<double>(proxy_driver->reset_node_nmt_command());
    }

    // start nmt
    if (it->second.nmt_state.start_command())
    {
      it->second.nmt_state.start_fbk = static_cast<double>(proxy_driver->start_node_nmt_command());
    }

    // tpdo data one shot mechanism
    if (it->second.tpdo_data.write_command())
    {
      if (!it->second.tpdo_data.prepare_data())
      {
        RCLCPP_ERROR(kLogger, "NodeID 0x%X: TPDO command out of range, not sent", it->first);
        continue;
      }
      try
      {
        proxy_driver->tpdo_transmit(it->second.tpdo_data.original_data);
      }
      catch (const std::exception & e)
      {
        std::cerr << e.what() << '\n';
      }
    }
  }

  publish_commands();
  return hardware_interface::return_type::OK;
}

std::string nodes_without_heartbeat(
  const std::map<uint16_t, std::shared_ptr<ros2_canopen::CanopenDriverInterface>> & drivers)
{
  std::string lost;
  for (const auto & [node_id, driver] : drivers)
  {
    if (driver->get_node_canopen_driver_interface()->heartbeat_lost())
    {
      lost += (lost.empty() ? "" : ", ") + std::to_string(node_id);
    }
  }
  return lost;
}

}  // namespace canopen_ros2_control

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(canopen_ros2_control::CanopenSystem, hardware_interface::SystemInterface)
