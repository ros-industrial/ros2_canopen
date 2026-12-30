#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "canopen_ros2_control/robot_system.hpp"

using canopen_ros2_control::Cia402Data;
using hardware_interface::CallbackReturn;

struct Probe : canopen_ros2_control::RobotSystem
{
  const std::vector<Cia402Data> & data() const { return robot_motor_data_; }
};

// (joint name, URDF channel or nullptr for "no param")
using Joints = std::vector<std::pair<std::string, const char *>>;

static CallbackReturn init(
  Probe & system, const Joints & joints, const std::string & bus_extra = "")
{
  const std::string bus = ::testing::TempDir() + "bus_434.yml";
  std::ofstream(bus) << "dev:\n  node_id: 2\n  driver: ros2_canopen::Cia402Driver\n"
                     << "  position_mode: 1\n"
                     << bus_extra;

  hardware_interface::HardwareComponentInterfaceParams params;
  auto & info = params.hardware_info;
  info.name = "robot";
  info.type = "system";
  info.hardware_parameters = {
    {"bus_config", bus}, {"master_config", "unused"}, {"can_interface_name", "unused"}};
  for (const auto & [name, channel] : joints)
  {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    joint.type = "joint";
    joint.parameters["device_name"] = "dev";
    if (channel) joint.parameters["channel"] = channel;
    info.joints.push_back(joint);
  }
  return system.on_init(params);
}

TEST(RobotSystemChannel, two_joints_one_node)
{
  Probe s;
  ASSERT_EQ(init(s, {{"a", "0"}, {"b", "1"}}), CallbackReturn::SUCCESS);
  ASSERT_EQ(s.data().size(), 2u);
  EXPECT_EQ(s.data()[0].node_id, s.data()[1].node_id);
  EXPECT_EQ(s.data()[0].channel, 0);
  EXPECT_EQ(s.data()[1].channel, 1);
}

TEST(RobotSystemChannel, no_param_defaults_to_zero)
{
  Probe s;
  ASSERT_EQ(init(s, {{"a", nullptr}}), CallbackReturn::SUCCESS);
  ASSERT_EQ(s.data().size(), 1u);
  EXPECT_EQ(s.data()[0].channel, 0);
}

TEST(RobotSystemChannel, bus_yml_fallback)
{
  Probe s;
  ASSERT_EQ(init(s, {{"a", nullptr}}, "  channel: 2\n"), CallbackReturn::SUCCESS);
  ASSERT_EQ(s.data().size(), 1u);
  EXPECT_EQ(s.data()[0].channel, 2);
}

TEST(RobotSystemChannel, urdf_overrides_bus_yml)
{
  Probe s;
  ASSERT_EQ(init(s, {{"a", "1"}}, "  channel: 2\n"), CallbackReturn::SUCCESS);
  ASSERT_EQ(s.data().size(), 1u);
  EXPECT_EQ(s.data()[0].channel, 1);
}

TEST(RobotSystemChannel, edge_values_accepted)
{
  Probe s;
  ASSERT_EQ(init(s, {{"a", "7"}, {"b", "255"}}), CallbackReturn::SUCCESS);
  ASSERT_EQ(s.data().size(), 2u);
  EXPECT_EQ(s.data()[0].channel, 7);
  EXPECT_EQ(s.data()[1].channel, 255);
}

TEST(RobotSystemChannel, invalid_values_not_loaded)
{
  for (const char * bad : {"-1", "256", "1x", "abc", "", "99999999999"})
  {
    Probe s;
    init(s, {{"a", bad}});
    EXPECT_TRUE(s.data().empty()) << "'" << bad << "'";
  }
}

// A bad joint must fail on_init instead of being dropped.
TEST(RobotSystemChannel, invalid_value_fails_on_init)
{
  Probe s;
  EXPECT_EQ(init(s, {{"a", "0"}, {"b", "1x"}}), CallbackReturn::ERROR)
    << "joints loaded: " << s.data().size() << " of 2";
}
