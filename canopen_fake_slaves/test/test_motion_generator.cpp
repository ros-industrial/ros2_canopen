// Copyright 2026 ROS-Industrial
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

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "canopen_fake_slaves/motion_generator.hpp"

// A move shorter than one unit must be profiled, not jumped to in one step.
TEST(MotionGenerator, FractionalMoveIsProfiled)
{
  MotionGenerator g(1.0, 2.0, 0.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  g.update(0.5);
  EXPECT_FALSE(g.getFinished());
  EXPECT_LT(g.update(0.5), 0.5);
}
