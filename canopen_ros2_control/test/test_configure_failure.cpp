//    Copyright 2026 ROS-Industrial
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

#include <cstdio>
#include <fstream>
#include <string>

#include "canopen_ros2_control/cia402_system.hpp"
#include "canopen_ros2_control/robot_system.hpp"

using hardware_interface::CallbackReturn;

template <typename System>
struct ConfigureFailure : testing::Test
{
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

using Systems = testing::Types<
  canopen_ros2_control::CanopenSystem, canopen_ros2_control::Cia402System,
  canopen_ros2_control::RobotSystem>;
TYPED_TEST_SUITE(ConfigureFailure, Systems);

// Hangs if clean() cancels the executor before its thread has started to spin.
TYPED_TEST(ConfigureFailure, unreadable_bus_config_returns_error)
{
  std::string bus = testing::TempDir() + "bus_configure_failure.yml";
  std::ofstream(bus) << "options:\n  dcf_path: .\n";

  hardware_interface::HardwareComponentInterfaceParams params;
  params.hardware_info.name = "system";
  params.hardware_info.type = "system";
  params.hardware_info.hardware_parameters = {
    {"bus_config", bus}, {"master_config", "unused"}, {"can_interface_name", "unused"}};
  TypeParam system;
  ASSERT_EQ(system.on_init(params), CallbackReturn::SUCCESS);  // RobotSystem reads the file here

  std::remove(bus.c_str());
  for (int i = 0; i < 10; ++i)
  {
    EXPECT_EQ(system.on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
  }
}
