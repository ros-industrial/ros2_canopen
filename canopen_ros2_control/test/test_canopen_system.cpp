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

//----------------------------------------------------------------------
/*!\file
 *
 * \author  Lovro Ivanov lovro.ivanov@gmail.com
 * \date    2022-06-29
 *
 */
//----------------------------------------------------------------------

#include <gmock/gmock.h>

#include <memory>
#include <string>
#include <vector>

#include "canopen_ros2_control/canopen_system.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{
const std::vector<std::string> kStateInterfaces = {
  "rpdo/index",
  "rpdo/subindex",
  "rpdo/data",
  "nmt/state",
  "emcy/error_code",
  "emcy/error_register",
  "emcy/manufacturer_error_code1",
  "emcy/manufacturer_error_code2",
  "emcy/manufacturer_error_code3",
  "emcy/manufacturer_error_code4",
  "emcy/manufacturer_error_code5"};

const std::vector<std::string> kCommandInterfaces = {"tpdo/index", "tpdo/subindex", "tpdo/data",
                                                     "tpdo/ons",   "nmt/reset",     "nmt/reset_fbk",
                                                     "nmt/start",  "nmt/start_fbk"};

std::vector<std::string> prefixed(
  const std::vector<std::string> & joints, const std::vector<std::string> & interfaces)
{
  std::vector<std::string> names;
  for (const auto & joint : joints)
  {
    for (const auto & interface : interfaces)
    {
      names.push_back(joint + "/" + interface);
    }
  }
  return names;
}
}  // namespace

class TestCanopenSystem : public ::testing::Test
{
protected:
  // joint1 declares some interfaces in the URDF, joint2 none, joint3 has no node_id
  const std::string canopen_system_ = R"(
    <ros2_control name="CanopenSystem" type="system">
      <hardware>
        <plugin>canopen_ros2_control/CanopenSystem</plugin>
      </hardware>
      <joint name="joint1">
        <param name="node_id">2</param>
        <state_interface name="nmt/state"/>
        <command_interface name="tpdo/data"/>
      </joint>
      <joint name="joint2">
        <param name="node_id">3</param>
      </joint>
      <joint name="joint3">
        <state_interface name="position"/>
      </joint>
    </ros2_control>
  )";

  std::unique_ptr<hardware_interface::ResourceManager> load()
  {
    return std::make_unique<hardware_interface::ResourceManager>(
      ros2_control_test_assets::urdf_head + canopen_system_ + ros2_control_test_assets::urdf_tail,
      std::make_shared<rclcpp::Clock>(), rclcpp::get_logger("test_canopen_system"));
  }
};

// Every CANopen interface is exported exactly once, whether or not the URDF declares it.
TEST_F(TestCanopenSystem, exports_canopen_interfaces_once_per_node)
{
  auto rm = load();

  auto expected_states = prefixed({"joint1", "joint2"}, kStateInterfaces);
  expected_states.push_back("joint3/position");
  EXPECT_THAT(rm->state_interface_keys(), ::testing::UnorderedElementsAreArray(expected_states));
  EXPECT_THAT(
    rm->command_interface_keys(),
    ::testing::UnorderedElementsAreArray(prefixed({"joint1", "joint2"}, kCommandInterfaces)));
}

// Destroying a never-configured system must not crash.
TEST_F(TestCanopenSystem, destroy_without_configure)
{
  auto rm = load();
  EXPECT_NO_THROW(rm.reset());
}

namespace
{
class GateSystem : public canopen_ros2_control::CanopenSystem
{
public:
  using CanopenSystem::pdo_output_enabled_;
  using CanopenSystem::updatePdoGate;

  // the URDF always declares the gpio 'drive_output'
  bool init(const std::string & hardware_parameters)
  {
    const std::string system = R"(
      <ros2_control name="CanopenSystem" type="system">
        <hardware>
          <plugin>canopen_ros2_control/CanopenSystem</plugin>)" +
                               hardware_parameters + R"(
        </hardware>
        <gpio name="drive_output">
          <command_interface name="enable"/>
        </gpio>
      </ros2_control>
    )";
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info =
      hardware_interface::parse_control_resources_from_urdf(
        ros2_control_test_assets::urdf_head + system + ros2_control_test_assets::urdf_tail)
        .front();
    if (on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
    {
      return false;
    }
    command_handles_ = on_export_command_interfaces();
    return true;
  }

  size_t command_count() const { return command_handles_.size(); }
  void command_gate(double value) { set_command("drive_output/enable", value); }

private:
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_handles_;
};

const char kGateParameter[] = R"(<param name="pdo_gate_interface">drive_output/enable</param>)";
}  // namespace

TEST(TestPdoGate, stays_closed_until_a_controller_opens_it)
{
  GateSystem system;
  ASSERT_TRUE(system.init(kGateParameter));
  EXPECT_EQ(system.command_count(), 1u);

  EXPECT_FALSE(system.updatePdoGate());
  EXPECT_FALSE(system.pdo_output_enabled_);

  system.command_gate(1.0);
  EXPECT_TRUE(system.updatePdoGate());
  EXPECT_TRUE(system.pdo_output_enabled_);
  EXPECT_FALSE(system.updatePdoGate());

  system.command_gate(0.0);
  EXPECT_TRUE(system.updatePdoGate());
  EXPECT_FALSE(system.pdo_output_enabled_);
}

TEST(TestPdoGate, output_stays_open_without_the_parameter)
{
  GateSystem system;
  ASSERT_TRUE(system.init(""));

  system.command_gate(0.0);
  EXPECT_FALSE(system.updatePdoGate());
  EXPECT_TRUE(system.pdo_output_enabled_);
}

// A typo must not leave the output open.
TEST(TestPdoGate, unknown_interface_fails_init)
{
  GateSystem system;
  EXPECT_FALSE(system.init(R"(<param name="pdo_gate_interface">drive_output/enabled</param>)"));
}
