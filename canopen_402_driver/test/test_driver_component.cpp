//    Copyright 2023 Christoph Hellmann Santos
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
#include <rclcpp/executors.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rclcpp_components/node_instance_wrapper.hpp>
#include <thread>
#include "canopen_402_driver/node_interfaces/node_canopen_402_driver.hpp"
#include "canopen_base_driver/node_interfaces/node_canopen_base_driver.hpp"
#include "gtest/gtest.h"
using namespace rclcpp_components;

TEST(ComponentLoad, test_load_component_1)
{
  rclcpp::init(0, nullptr);
  auto exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  std::vector<ComponentManager::ComponentResource> resources =
    manager->get_component_resources("canopen_402_driver");

  EXPECT_EQ(2u, resources.size());

  auto factory = manager->create_component_factory(resources[0]);
  auto instance_wrapper =
    factory->create_node_instance(rclcpp::NodeOptions().use_global_arguments(false));

  rclcpp::shutdown();
}

TEST(ComponentLoad, test_load_component_2)
{
  rclcpp::init(0, nullptr);
  auto exec = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec);

  std::vector<ComponentManager::ComponentResource> resources =
    manager->get_component_resources("canopen_402_driver");

  EXPECT_EQ(2u, resources.size());

  auto factory = manager->create_component_factory(resources[1]);
  auto instance_wrapper =
    factory->create_node_instance(rclcpp::NodeOptions().use_global_arguments(false));

  rclcpp::shutdown();
}

namespace ros2_canopen
{
class Motor402ModeTest : public ::testing::Test
{
protected:
  using Trigger = std_srvs::srv::Trigger;

  class Motor : public Motor402
  {
  public:
    Motor() : Motor402(nullptr, State402::Switched_On, 5, 1) {}
    uint16_t requested_mode = MotorBase::No_Mode;

  private:
    bool isModeSupportedByDevice(uint16_t mode) override
    {
      requested_mode = mode;
      return false;
    }
  };

  class Driver : public node_interfaces::NodeCanopen402Driver<rclcpp::Node>
  {
  public:
    explicit Driver(rclcpp::Node * node) : NodeCanopen402Driver(node) { channels_.resize(2); }

    void activateChannel(std::shared_ptr<Motor402> motor)
    {
      channels_[1].motor = motor;
      activated_.store(true);
    }
  };

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("test_mode_request");
    driver = std::make_shared<Driver>(node.get());
    motor = std::make_shared<Motor>();
  }

  void TearDown() override
  {
    driver.reset();
    node.reset();
    rclcpp::shutdown();
  }

  // Supply the same state that switchMode and readState would obtain from the drive.
  void selectMode(ModeSharedPtr selected, uint16_t displayed)
  {
    motor->selected_mode_ = selected;
    motor->mode_id_ = displayed;
    driver->activateChannel(motor);
  }

  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<Driver> driver;
  std::shared_ptr<Motor> motor;
};

TEST_F(Motor402ModeTest, RepeatPositionModePreservesTarget)
{
  auto position = std::make_shared<ProfiledPositionMode>(nullptr);
  ASSERT_TRUE(position->start());
  ASSERT_TRUE(position->setTarget(42));
  selectMode(position, MotorBase::Profiled_Position);

  auto reply = std::make_shared<Trigger::Response>();
  driver->handle_set_mode_position(std::make_shared<Trigger::Request>(), reply, 1);
  EXPECT_TRUE(reply->success);
  EXPECT_EQ(MotorBase::No_Mode, motor->requested_mode);
  EXPECT_TRUE(position->hasTarget());
  EXPECT_EQ(42, position->getTarget());
}

TEST_F(Motor402ModeTest, RepeatVelocityModeRequiresMatchingDisplay)
{
  auto velocity = std::make_shared<ProfiledVelocityMode>(nullptr);
  selectMode(velocity, MotorBase::No_Mode);
  auto request = std::make_shared<Trigger::Request>();
  auto reply = std::make_shared<Trigger::Response>();
  driver->handle_set_mode_velocity(request, reply, 1);
  EXPECT_FALSE(reply->success);

  selectMode(velocity, MotorBase::Profiled_Velocity);
  driver->handle_set_mode_velocity(request, reply, 1);
  EXPECT_TRUE(reply->success);
}

TEST_F(Motor402ModeTest, DifferentModeStillChecksDeviceSupport)
{
  selectMode(std::make_shared<ProfiledPositionMode>(nullptr), MotorBase::Profiled_Position);
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::Profiled_Velocity, 1));
  EXPECT_EQ(MotorBase::Profiled_Velocity, motor->requested_mode);
  EXPECT_EQ(MotorBase::Profiled_Position, motor->getMode());
}

TEST_F(Motor402ModeTest, RejectsInactiveMissingAndInvalidChannels)
{
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::Profiled_Position, 1));
  selectMode(nullptr, MotorBase::No_Mode);
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::Profiled_Position, 0));
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::Profiled_Position, 2));
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::No_Mode, 1));
  EXPECT_FALSE(driver->set_operation_mode(MotorBase::Homing, 1));
}
}  // namespace ros2_canopen
