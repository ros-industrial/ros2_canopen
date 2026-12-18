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

#include <chrono>
#include "canopen_core/device_container.hpp"
#include "canopen_core/device_container_error.hpp"
#include "canopen_core/driver_error.hpp"
#include "canopen_core/master_error.hpp"
#include "gmock/gmock.h"
#include "gtest/gtest.h"
using namespace std::chrono_literals;
using namespace ros2_canopen;
using namespace testing;

TEST(DriverErrorTest, test_what)
{
  DriverException test_obj("hello");
  EXPECT_TRUE(std::string("hello").compare(test_obj.what()) == 0);
}

TEST(MasterErrorTest, test_what)
{
  MasterException test_obj("hello");
  EXPECT_TRUE(std::string("hello").compare(test_obj.what()) == 0);
}

TEST(ErrorTest, test_what_through_std_exception)
{
  // callers catch these as std::exception, so what() must override the virtual
  auto what = [](const std::exception & e) { return std::string(e.what()); };
  EXPECT_EQ(what(DriverException("driver failed")), "driver failed");
  EXPECT_EQ(what(MasterException("master failed")), "master failed");
  EXPECT_EQ(what(DeviceContainerException("container failed")), "container failed");
}

TEST(DeviceContainerErrorTest, test_shutdown_without_master)
{
  // init() can fail before the master is loaded; shutdown() then runs with no master
  rclcpp::init(0, nullptr);
  auto container = std::make_shared<DeviceContainer>();
  container->shutdown();
  container.reset();  // the destructor calls shutdown() again
  rclcpp::shutdown();
}

TEST(DeviceContainerErrorTest, test_what)
{
  DeviceContainerException test_obj("hello");
  EXPECT_TRUE(std::string("hello").compare(test_obj.what()) == 0);
}
