//    Copyright 2026 ros2_canopen contributors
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
#include <gtest/gtest.h>
#include <cstdint>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include "canopen_402_driver/mode_target_helper.hpp"
#include "canopen_402_driver/node_interfaces/node_canopen_402_driver.hpp"
#include "canopen_core/driver_error.hpp"
#include "yaml-cpp/yaml.h"

using ros2_canopen::ModeTargetHelper;

class TestTargetHelper : public ModeTargetHelper<int32_t>
{
public:
  TestTargetHelper() : ModeTargetHelper<int32_t>(1) {}
  bool read(const uint16_t &) override { return true; }
  bool write(OpModeAccesser &) override { return true; }
};

TEST(ModeTargetHelper, rejects_non_finite_targets)
{
  TestTargetHelper helper;
  helper.start();
  EXPECT_FALSE(helper.setTarget(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(helper.setTarget(-std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(helper.setTarget(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(helper.hasTarget());
}

TEST(ModeTargetHelper, clamps_finite_targets)
{
  TestTargetHelper helper;
  helper.start();
  EXPECT_TRUE(helper.setTarget(1e12));
  EXPECT_TRUE(helper.hasTarget());
  EXPECT_EQ(helper.getTarget(), std::numeric_limits<int32_t>::max());
  EXPECT_TRUE(helper.setTarget(-1e12));
  EXPECT_EQ(helper.getTarget(), std::numeric_limits<int32_t>::min());
}

// Runs init() and configure() of a 402 driver with the given extra config lines
static void configure(const std::string & extra_config)
{
  struct Context
  {
    Context() { rclcpp::init(0, nullptr); }
    ~Context() { rclcpp::shutdown(); }
  } context;
  auto node = std::make_shared<rclcpp::Node>("cia402");
  ros2_canopen::node_interfaces::NodeCanopen402Driver<rclcpp::Node> driver(node.get());
  auto iface = static_cast<ros2_canopen::node_interfaces::NodeCanopenDriverInterface *>(&driver);
  iface->init();
  node->set_parameter(rclcpp::Parameter("container_name", "none"));
  node->set_parameter(rclcpp::Parameter("node_id", 1));
  node->set_parameter(rclcpp::Parameter("non_transmit_timeout", 100));
  node->set_parameter(rclcpp::Parameter(
    "config",
    "node_id: 1\ndriver: \"ros2_canopen::Cia402Driver\"\npackage: \"canopen_402_driver\"\ndcf: "
    "\"simple.eds\"\ndcf_path: \"\"\n" +
      extra_config));
  iface->configure();
}

// n channels with valid service names (the default names "<node>/<n>" are not)
static std::string channels(int n)
{
  std::string config = "num_channels: " + std::to_string(n) + "\nchannel_names: [";
  for (int i = 0; i < n; ++i)
  {
    config += (i ? ", axis" : "axis") + std::to_string(i);
  }
  return config + "]\n";
}

TEST(NodeCanopen402Driver, accepts_defaults_and_valid_values)
{
  EXPECT_NO_THROW(configure(""));
  EXPECT_NO_THROW(configure("switching_state: 2\n" + channels(8)));
  EXPECT_NO_THROW(configure("switching_state: 5\nnum_channels: 1\n"));
  EXPECT_NO_THROW(configure("switching_state:\nnum_channels: null\n"));  // blank means unset
}

TEST(NodeCanopen402Driver, rejects_switching_state_the_master_cannot_command)
{
  using ros2_canopen::DriverException;
  EXPECT_THROW(configure("switching_state: 8\n"), DriverException);  // Fault
  EXPECT_THROW(configure("switching_state: 6\n"), DriverException);  // Quick Stop Active
  EXPECT_THROW(configure("switching_state: 1\n"), DriverException);  // Not Ready To Switch On
}

TEST(NodeCanopen402Driver, rejects_more_axes_than_the_profile_has)
{
  using ros2_canopen::DriverException;
  EXPECT_THROW(configure(channels(9)), DriverException);
  EXPECT_THROW(configure(channels(33)), DriverException);
  EXPECT_THROW(configure("num_channels: 0\n"), DriverException);
}

// A value that is not an integer must not silently fall back to the default
TEST(NodeCanopen402Driver, rejects_malformed_switching_state_and_num_channels)
{
  EXPECT_THROW(configure("switching_state: 2.0\n"), YAML::BadConversion);
  EXPECT_THROW(configure("switching_state: Switch_On_Disabled\n"), YAML::BadConversion);
  EXPECT_THROW(configure("num_channels: 2.0\n"), YAML::BadConversion);
}
