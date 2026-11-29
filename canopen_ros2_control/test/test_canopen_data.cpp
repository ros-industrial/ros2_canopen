// Copyright (c) 2026, ROS-Industrial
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

#include <gmock/gmock.h>

#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "canopen_ros2_control/canopen_system.hpp"

using canopen_ros2_control::WORos2ControlCoData;

namespace
{
WORos2ControlCoData tpdo(const std::string & type, double data)
{
  WORos2ControlCoData tpdo;
  tpdo.set_co_data_type(type);
  tpdo.index = 0x4000;
  tpdo.subindex = 1;
  tpdo.data = data;
  tpdo.original_data = {0xFFFF, 0xFF, 0xFFFFFFFF};  // stale bytes from an earlier command
  return tpdo;
}
}  // namespace

TEST(TestCanopenData, tpdo_data_clears_unused_bytes)
{
  auto data = tpdo("uint8_t", 5.0);
  ASSERT_TRUE(data.prepare_data());
  EXPECT_EQ(data.original_data.index_, 0x4000);
  EXPECT_EQ(data.original_data.subindex_, 1);
  EXPECT_EQ(data.original_data.data_, 5u);

  data = tpdo("int16_t", -1.0);
  ASSERT_TRUE(data.prepare_data());
  EXPECT_EQ(data.original_data.data_, 0xFFFFu);
}

TEST(TestCanopenData, tpdo_data_rejects_values_outside_type)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & [type, value] : std::vector<std::pair<std::string, double>>{
         {"int32_t", nan},
         {"int32_t", inf},
         {"int32_t", 2147483648.0},
         {"uint8_t", 256.0},
         {"uint32_t", -1.0},
         {"bool", 2.0}})
  {
    auto data = tpdo(type, value);
    EXPECT_FALSE(data.prepare_data()) << type << " " << value;
    EXPECT_EQ(data.original_data.data_, 0xFFFFFFFFu) << type << " " << value;
  }

  auto data = tpdo("int32_t", 1.0);
  data.index = nan;
  EXPECT_FALSE(data.prepare_data());
}
