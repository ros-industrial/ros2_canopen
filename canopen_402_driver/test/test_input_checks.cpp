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
#include <rclcpp/rclcpp.hpp>
#include "canopen_402_driver/mode_target_helper.hpp"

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
