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

#ifndef NODE_CANOPEN_BASE_DRIVER_IMPL
#define NODE_CANOPEN_BASE_DRIVER_IMPL
#include "canopen_base_driver/node_interfaces/node_canopen_base_driver.hpp"
#include "canopen_core/driver_error.hpp"

using namespace ros2_canopen::node_interfaces;

template <class NODETYPE>
NodeCanopenBaseDriver<NODETYPE>::NodeCanopenBaseDriver(NODETYPE * node)
: ros2_canopen::node_interfaces::NodeCanopenDriver<NODETYPE>(node),
  diagnostic_enabled_(false),
  diagnostic_collector_(new DiagnosticsCollector())
{
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::init(bool called_from_base)
{
}

template <>
void NodeCanopenBaseDriver<rclcpp_lifecycle::LifecycleNode>::configure(bool called_from_base)
{
  try
  {
    this->non_transmit_timeout_ =
      std::chrono::milliseconds(this->config_["non_transmit_timeout"].as<int>());
  }
  catch (...)
  {
  }
  RCLCPP_INFO_STREAM(
    this->node_->get_logger(),
    "Non transmit timeout " << static_cast<int>(this->non_transmit_timeout_.count()) << "ms");

  try
  {
    polling_ = this->config_["polling"].as<bool>();
  }
  catch (...)
  {
    RCLCPP_WARN(this->node_->get_logger(), "Could not read polling from config, setting to true.");
    polling_ = true;
  }
  if (polling_)
  {
    try
    {
      period_ms_ = this->config_["period"].as<std::uint32_t>();
    }
    catch (...)
    {
      RCLCPP_WARN(this->node_->get_logger(), "Could not read period from config, setting to 10ms");
      period_ms_ = 10;
    }
  }

  // Diagnostic components
  try
  {
    diagnostic_enabled_ = this->config_["diagnostics"]["enable"].as<bool>();
  }
  catch (...)
  {
    RCLCPP_WARN(
      this->node_->get_logger(),
      "Could not read `diagnostics/enable` from config, setting to false.");
    diagnostic_enabled_ = false;
  }
  if (diagnostic_enabled_.load())
  {
    try
    {
      diagnostic_period_ms_ = this->config_["diagnostics"]["period"].as<std::uint32_t>();
    }
    catch (...)
    {
      RCLCPP_ERROR(
        this->node_->get_logger(),
        "Could not read `diagnostics/period` from config, setting to 1000ms");
      diagnostic_period_ms_ = 1000;
    }

    diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(this->node_);
    diagnostic_updater_->setHardwareID(std::to_string(this->node_id_));
  }

  std::optional<int> sdo_timeout_ms;
  try
  {
    sdo_timeout_ms = std::optional(this->config_["sdo_timeout_ms"].as<int>());
  }
  catch (...)
  {
  }
  sdo_timeout_ms_ = sdo_timeout_ms.value_or(20);

  std::optional<int> boot_timeout_ms;
  try
  {
    boot_timeout_ms = std::optional(this->config_["boot_timeout_ms"].as<int>());
  }
  catch (...)
  {
  }
  boot_timeout_ms_ = boot_timeout_ms.value_or(1000);
}
template <>
void NodeCanopenBaseDriver<rclcpp::Node>::configure(bool called_from_base)
{
  try
  {
    this->non_transmit_timeout_ =
      std::chrono::milliseconds(this->config_["non_transmit_timeout"].as<int>());
  }
  catch (...)
  {
  }
  RCLCPP_INFO_STREAM(
    this->node_->get_logger(),
    "Non transmit timeout " << static_cast<int>(this->non_transmit_timeout_.count()) << "ms");

  try
  {
    polling_ = this->config_["polling"].as<bool>();
  }
  catch (...)
  {
    RCLCPP_WARN(this->node_->get_logger(), "Could not read polling from config, setting to true.");
    polling_ = true;
  }
  if (polling_)
  {
    try
    {
      period_ms_ = this->config_["period"].as<std::uint32_t>();
    }
    catch (...)
    {
      RCLCPP_WARN(this->node_->get_logger(), "Could not read period from config, setting to 10ms");
      period_ms_ = 10;
    }
    // Lifecycle drivers are configured after the container loaded them and keep their own timer.
    shared_poll_ = polling_ && period_ms_ > 0;
  }

  // Diagnostic components
  try
  {
    diagnostic_enabled_ = this->config_["diagnostics"]["enable"].as<bool>();
  }
  catch (...)
  {
    RCLCPP_WARN(
      this->node_->get_logger(),
      "Could not read `diagnostics/enable` from config, setting to false.");
    diagnostic_enabled_ = false;
  }
  if (diagnostic_enabled_.load())
  {
    try
    {
      diagnostic_period_ms_ = this->config_["diagnostics"]["period"].as<std::uint32_t>();
    }
    catch (...)
    {
      RCLCPP_WARN(
        this->node_->get_logger(),
        "Could not read `diagnostics/period` from config, setting to 1000ms");
      diagnostic_period_ms_ = 1000;
    }

    diagnostic_updater_ = std::make_shared<diagnostic_updater::Updater>(this->node_);
    diagnostic_updater_->setHardwareID(std::to_string(this->node_id_));
  }

  std::optional<int> sdo_timeout_ms;
  try
  {
    sdo_timeout_ms = std::optional(this->config_["sdo_timeout_ms"].as<int>());
  }
  catch (...)
  {
  }
  sdo_timeout_ms_ = sdo_timeout_ms.value_or(20);

  std::optional<int> boot_timeout_ms;
  try
  {
    boot_timeout_ms = std::optional(this->config_["boot_timeout_ms"].as<int>());
  }
  catch (...)
  {
  }
  boot_timeout_ms_ = boot_timeout_ms.value_or(1000);
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::activate(bool called_from_base)
{
  nmt_state_publisher_thread_ =
    std::thread(std::bind(&NodeCanopenBaseDriver<NODETYPE>::nmt_listener, this));
  emcy_queue_ = this->lely_driver_->get_emcy_queue();
  rpdo_queue_ = this->lely_driver_->get_rpdo_queue();
  if (shared_poll_)
  {
    RCLCPP_INFO(this->node_->get_logger(), "Starting with shared polling mode.");
  }
  else if (polling_)
  {
    RCLCPP_INFO(this->node_->get_logger(), "Starting with polling mode.");
    poll_timer_ = this->node_->create_wall_timer(
      std::chrono::milliseconds(period_ms_),
      std::bind(&NodeCanopenBaseDriver<NODETYPE>::poll_timer_callback, this), this->timer_cbg_);
  }
  else
  {
    RCLCPP_INFO(this->node_->get_logger(), "Starting with event mode.");
    this->lely_driver_->set_sync_function(
      std::bind(&NodeCanopenBaseDriver<NODETYPE>::poll_timer_callback, this));
  }

  if (diagnostic_enabled_.load())
  {
    RCLCPP_INFO(this->node_->get_logger(), "Starting with diagnostics enabled.");
    diagnostic_updater_->add(
      "diagnostic updater", this, &NodeCanopenBaseDriver<NODETYPE>::diagnostic_callback);
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::deactivate(bool called_from_base)
{
  nmt_state_publisher_thread_.join();
  if (poll_timer_)
  {
    poll_timer_->cancel();
  }
  emcy_queue_.reset();
  rpdo_queue_.reset();
  if (diagnostic_enabled_.load())
  {
    diagnostic_updater_->removeByName("diagnostic updater");
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::cleanup(bool called_from_base)
{
  NodeCanopenDriver<NODETYPE>::cleanup(called_from_base);
  // this->lely_driver_->unset_sync_function();
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::shutdown(bool called_from_base)
{
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::add_to_master()
{
  RCLCPP_INFO(this->node_->get_logger(), "eds file %s", this->eds_.c_str());
  RCLCPP_INFO(this->node_->get_logger(), "bin file %s", this->bin_.c_str());
  std::shared_ptr<std::promise<std::shared_ptr<ros2_canopen::LelyDriverBridge>>> prom;
  prom = std::make_shared<std::promise<std::shared_ptr<ros2_canopen::LelyDriverBridge>>>();
  std::future<std::shared_ptr<ros2_canopen::LelyDriverBridge>> f = prom->get_future();
  // The task must not touch `this`: after a timeout below, the driver may be destroyed before
  // the event loop runs it.
  this->exec_->post(
    [prom, exec = this->exec_, master = this->master_, node_id = this->node_id_,
     name = std::string(this->node_->get_name()), eds = this->eds_, bin = this->bin_,
     sdo_timeout = std::chrono::milliseconds(this->sdo_timeout_ms_),
     boot_timeout = std::chrono::milliseconds(this->boot_timeout_ms_)]()
    {
      // Lely runs posted tasks as noexcept: an exception escaping here terminates the process.
      try
      {
        prom->set_value(std::make_shared<ros2_canopen::LelyDriverBridge>(
          *exec, *master, node_id, name, eds, bin, sdo_timeout, boot_timeout));
      }
      catch (...)
      {
        prom->set_exception(std::current_exception());
      }
    });

  auto future_status = f.wait_for(this->non_transmit_timeout_);
  if (future_status != std::future_status::ready)
  {
    RCLCPP_ERROR(this->node_->get_logger(), "Adding timed out.");
    // The task may still finish; hand our share of its result to the event loop so a late driver
    // is destroyed there, not on this thread.
    this->exec_->post([late = std::make_shared<decltype(f)>(std::move(f))]() {});
    throw DriverException("add_to_master: adding timed out");
  }
  {
    std::scoped_lock<std::mutex> lock(this->driver_mutex_);
    this->lely_driver_ = f.get();
    this->driver_ = std::static_pointer_cast<lely::canopen::BasicDriver>(this->lely_driver_);
  }
  if (!this->lely_driver_->IsReady())
  {
    bool boot_success = false;
    int boot_attempts = 0;
    const int max_boot_attempts = 3;  // 1 retry allowed
    RCLCPP_INFO(this->node_->get_logger(), "Wait for device to boot...");
    while (!boot_success && boot_attempts < max_boot_attempts)
    {
      boot_attempts++;
      try
      {
        this->lely_driver_->wait_for_boot();  // This will block and throw on failure
        boot_success = true;
        RCLCPP_INFO(this->node_->get_logger(), "Driver booted and ready.");
      }
      catch (const std::exception & e)
      {
        RCLCPP_ERROR(
          this->node_->get_logger(), "Boot attempt %d failed: %s", boot_attempts, e.what());

        if (boot_attempts < max_boot_attempts)
        {
          RCLCPP_INFO(this->node_->get_logger(), "Sending NMT reset before retrying boot");
          this->lely_driver_->nmt_command(canopen::NmtCommand::RESET_NODE);
          this->lely_driver_->Boot();  // Trigger boot again
          RCLCPP_WARN(this->node_->get_logger(), "Retrying boot configuration...");
        }
        else
        {
          RCLCPP_ERROR(this->node_->get_logger(), "Boot failed after %d attempts", boot_attempts);
        }
      }
    }
    if (!boot_success)
    {
      // The Lely driver must be destroyed on the Lely event loop thread, otherwise
      // destroying the device container later aborts in ev_fiber_exec_fini().
      remove_lely_driver();
      throw DriverException(
        std::string("Boot failed after ") + std::to_string(boot_attempts) + " attempts");
    }
  }

  if (diagnostic_enabled_.load())
  {
    diagnostic_collector_->updateAll(
      diagnostic_msgs::msg::DiagnosticStatus::OK, "Device ready", "DEVICE", "Added to master.");
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::remove_from_master()
{
  // activated_ is already false, so no further shared poll starts once the running one is done.
  std::scoped_lock<std::mutex> poll_lock(this->shared_poll_mutex_);
  if (!remove_lely_driver())
  {
    throw DriverException("remove_from_master: removing timed out");
  }
  if (diagnostic_enabled_.load())
  {
    diagnostic_collector_->updateAll(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Device removed", "DEVICE",
      "Removed from master.");
  }
}

template <class NODETYPE>
bool NodeCanopenBaseDriver<NODETYPE>::remove_lely_driver()
{
  std::shared_ptr<std::promise<void>> prom = std::make_shared<std::promise<void>>();
  auto f = prom->get_future();
  std::shared_ptr<lely::canopen::BasicDriver> driver;
  std::shared_ptr<ros2_canopen::LelyDriverBridge> lely_driver;
  {
    std::scoped_lock<std::mutex> lock(this->driver_mutex_);
    driver = std::move(this->driver_);
    lely_driver = std::move(this->lely_driver_);
  }
  // The task owns the drivers instead of capturing `this`, which may be gone after a timeout.
  this->exec_->post(
    [prom, driver = std::move(driver), lely_driver = std::move(lely_driver)]() mutable
    {
      driver.reset();
      lely_driver.reset();
      prom->set_value();
    });
  return f.wait_for(this->non_transmit_timeout_) == std::future_status::ready;
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::nmt_listener()
{
  while (rclcpp::ok())
  {
    std::future<lely::canopen::NmtState> f;
    {
      std::scoped_lock<std::mutex> lock(this->driver_mutex_);
      // deactivate() resets lely_driver_ before joining this thread. An NMT event
      // arriving in between must not bring the loop back here. activated_ is not checked:
      // activate() starts this thread before it sets activated_.
      if (!this->lely_driver_) return;
      f = this->lely_driver_->async_request_nmt();
    }
    while (f.wait_for(this->non_transmit_timeout_) != std::future_status::ready)
    {
      if (!this->activated_.load()) return;
    }
    try
    {
      auto state = f.get();
      if (nmt_state_cb_)
      {
        nmt_state_cb_(state, this->node_id_);
      }
      on_nmt(state);
    }
    catch (const std::future_error & e)
    {
      break;
    }
  }
}
template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::on_nmt(canopen::NmtState nmt_state)
{
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::on_rpdo(COData data)
{
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::on_emcy(COEmcy emcy)
{
  diagnostic_collector_->summary(
    diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Emergency message received");
  std::string emcy_msg = "Emergency message: ";
  emcy_msg.append("eec: ");
  emcy_msg.append(std::to_string(emcy.eec));
  emcy_msg.append(" er: ");
  emcy_msg.append(std::to_string(emcy.er));
  emcy_msg.append(" msef: ");
  for (auto & msef : emcy.msef)
  {
    emcy_msg.append(std::to_string(msef));
    emcy_msg.append(" ");
  }
  diagnostic_collector_->add("EMCY", emcy_msg);
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::rdpo_listener()
{
  RCLCPP_INFO(this->node_->get_logger(), "Starting RPDO Listener");
  auto q = lely_driver_->get_rpdo_queue();
  while (rclcpp::ok())
  {
    ros2_canopen::COData rpdo;
    while (!q->wait_and_pop_for(this->non_transmit_timeout_, rpdo))
    {
      if (!this->activated_.load()) return;
    }
    try
    {
      if (rpdo_cb_)
      {
        rpdo_cb_(rpdo, this->node_id_);
      }
      on_rpdo(rpdo);
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR_STREAM(this->node_->get_logger(), "RPDO Listener error: " << e.what());
      break;
    }
  }
}
template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::shared_poll()
{
  std::scoped_lock<std::mutex> lock(this->shared_poll_mutex_);
  if (this->activated_.load())
  {
    poll_timer_callback();
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::poll_timer_callback()
{
  for (int i = 0; i < 10; i++)
  {
    auto opt = emcy_queue_->try_pop();
    if (!opt.has_value())
    {
      break;
    }
    try
    {
      if (emcy_cb_)
      {
        emcy_cb_(opt.value(), this->node_id_);
      }
      on_emcy(opt.value());
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR_STREAM(this->node_->get_logger(), "EMCY poll error: " << e.what());
      break;
    }
  }
  for (int i = 0; i < 10; i++)
  {
    auto opt = rpdo_queue_->try_pop();
    if (!opt.has_value())
    {
      break;
    }
    try
    {
      if (rpdo_cb_)
      {
        rpdo_cb_(opt.value(), this->node_id_);
      }
      on_rpdo(opt.value());
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR_STREAM(this->node_->get_logger(), "RPDO Poll error: " << e.what());
      break;
    }
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::emcy_listener()
{
  RCLCPP_INFO(this->node_->get_logger(), "Starting EMCY Listener");
  auto q = lely_driver_->get_emcy_queue();
  while (rclcpp::ok())
  {
    ros2_canopen::COEmcy emcy;
    while (!q->wait_and_pop_for(this->non_transmit_timeout_, emcy))
    {
      if (!this->activated_.load()) return;
    }
    try
    {
      if (emcy_cb_)
      {
        emcy_cb_(emcy, this->node_id_);
      }
      on_emcy(emcy);
    }
    catch (const std::exception & e)
    {
      RCLCPP_ERROR_STREAM(this->node_->get_logger(), "EMCY Listener error: " << e.what());
      break;
    }
  }
}

template <class NODETYPE>
void NodeCanopenBaseDriver<NODETYPE>::diagnostic_callback(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
}

#endif
