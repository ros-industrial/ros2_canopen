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

#include <gtest/gtest.h>

#include <memory>
#include <set>
#include <string>

#include "canopen_402_driver/node_interfaces/node_canopen_402_driver.hpp"

class ModeServicesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("motor");
    driver_ = std::make_unique<ros2_canopen::node_interfaces::NodeCanopen402Driver<rclcpp::Node>>(
      node_.get());
    interface().init();
  }
  void TearDown() override
  {
    driver_.reset();
    node_.reset();
    rclcpp::shutdown();
  }
  ros2_canopen::node_interfaces::NodeCanopenDriverInterface & interface() { return *driver_; }
  void configure(const std::string & extra)
  {
    node_->set_parameter(
      rclcpp::Parameter("config", "node_id: 1\ndcf: simple.eds\ndcf_path: ''\n" + extra));
    interface().configure();
  }
  std::set<std::string> services(const std::string & suffix)
  {
    std::set<std::string> names;
    for (const auto & entry : node_->get_service_names_and_types_by_node("motor", "/"))
    {
      const std::string & name = entry.first;
      if (
        name.size() >= suffix.size() &&
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
      {
        names.insert(name);
      }
    }
    return names;
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<ros2_canopen::node_interfaces::NodeCanopen402Driver<rclcpp::Node>> driver_;
};

TEST_F(ModeServicesTest, AllModesAreOfferedByDefault)
{
  configure("");
  EXPECT_EQ(
    services("_mode"), (std::set<std::string>{
                         "/motor/position_mode", "/motor/velocity_mode", "/motor/torque_mode",
                         "/motor/cyclic_velocity_mode", "/motor/cyclic_position_mode",
                         "/motor/cyclic_torque_mode", "/motor/interpolated_position_mode"}));
}

TEST_F(ModeServicesTest, OnlyConfiguredModesAreOfferedAndOtherServicesStay)
{
  configure("mode_services: [velocity_mode]\n");
  EXPECT_EQ(services("_mode"), (std::set<std::string>{"/motor/velocity_mode"}));
  for (const char * name : {"init", "enable", "disable", "halt", "recover", "target"})
  {
    EXPECT_EQ(services(std::string("/motor/") + name).size(), 1u) << name;
  }
}

TEST_F(ModeServicesTest, UnknownOrEmptyListIsRejected)
{
  EXPECT_THROW(configure("mode_services: [velocity]\n"), ros2_canopen::DriverException);
  EXPECT_THROW(configure("mode_services: []\n"), ros2_canopen::DriverException);
}
