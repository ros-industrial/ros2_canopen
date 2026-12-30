//    Copyright 2022 Harshavadan Deshpande
//                   Christoph Hellmann Santos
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

#ifndef CANOPEN_CORE__SHARED_POLLER_HPP_
#define CANOPEN_CORE__SHARED_POLLER_HPP_

#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace ros2_canopen
{
/**
 * @brief Polls several drivers from one timer per period.
 *
 * Each driver owning a wall timer wakes the executor once per driver and period. Drivers
 * registered here with the same period are polled one after another in a single wake-up.
 * A blocking poll therefore delays the drivers registered after it.
 */
class SharedPoller
{
public:
  explicit SharedPoller(rclcpp::Node & node) : node_(node) {}
  ~SharedPoller() { stop(); }

  SharedPoller(const SharedPoller &) = delete;
  SharedPoller & operator=(const SharedPoller &) = delete;

  /// Registers poll to be called every period_ms, in registration order.
  void add(uint32_t period_ms, std::function<void()> poll)
  {
    auto & group = groups_[period_ms];
    if (group)
    {
      std::scoped_lock lock(group->mutex);
      group->polls.push_back(std::move(poll));
      return;
    }
    group = std::make_shared<Group>();
    group->polls.push_back(std::move(poll));
    group->cbg = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    group->timer = node_.create_wall_timer(
      std::chrono::milliseconds(period_ms),
      [weak_group = std::weak_ptr<Group>(group), logger = node_.get_logger()]()
      {
        if (auto locked = weak_group.lock())
        {
          run(*locked, logger);
        }
      },
      group->cbg);
  }

  /// Stops all timers. No poll is running or will be started once this returns.
  void stop()
  {
    for (auto & entry : groups_)
    {
      entry.second->timer->cancel();
      std::scoped_lock lock(entry.second->mutex);
      entry.second->polls.clear();
    }
    groups_.clear();
  }

private:
  struct Group
  {
    std::mutex mutex;
    std::vector<std::function<void()>> polls;
    rclcpp::CallbackGroup::SharedPtr cbg;
    rclcpp::TimerBase::SharedPtr timer;
  };

  static void run(Group & group, const rclcpp::Logger & logger)
  {
    std::scoped_lock lock(group.mutex);
    for (auto & poll : group.polls)
    {
      // One failing driver must not keep the others from being polled.
      try
      {
        poll();
      }
      catch (const std::exception & e)
      {
        RCLCPP_ERROR(logger, "Shared poll error: %s", e.what());
      }
    }
  }

  rclcpp::Node & node_;
  std::map<uint32_t, std::shared_ptr<Group>> groups_;
};
}  // namespace ros2_canopen

#endif  // CANOPEN_CORE__SHARED_POLLER_HPP_
