// Copyright (c) 2022, Stogl Robotics Consulting UG (haftungsbeschränkt)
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

#include "test_canopen_proxy_controller.hpp"

#include "canopen_ros2_controllers/cia402_device_controller.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class CanopenProxyControllerTest
: public CanopenProxyControllerFixture<TestableCanopenProxyController>
{
};

// When there are many mandatory parameters, set all by default and remove one by one in a
// parameterized test
TEST_P(CanopenProxyControllerTestParameterizedParameters, one_parameter_is_missing)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_ERROR);
}

// TODO(anyone): the new gtest version after 1.8.0 uses INSTANTIATE_TEST_SUITE_P
INSTANTIATE_TEST_SUITE_P(
  MissingMandatoryParameterDuringConfiguration, CanopenProxyControllerTestParameterizedParameters,
  ::testing::Values(
    std::make_tuple(std::string("joint"), rclcpp::ParameterValue(std::string({})))));

TEST_F(CanopenProxyControllerTest, joint_names_parameter_not_set)
{
  SetUpController(false);

  ASSERT_TRUE(controller_->joint_name_.empty());

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_ERROR);

  ASSERT_TRUE(controller_->joint_name_.empty());
}

TEST_F(CanopenProxyControllerTest, all_parameters_set_configure_success)
{
  SetUpController();

  ASSERT_TRUE(controller_->joint_name_.empty());

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  // check that the message is reset
  auto msg = controller_->input_cmd_.readFromNonRT();

  ASSERT_THAT(controller_->joint_name_, joint_name_);
}

TEST_F(CanopenProxyControllerTest, check_exported_intefaces)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);

  auto command_intefaces = controller_->command_interface_configuration();
  ASSERT_EQ(command_intefaces.names.size(), joint_command_values_.size());
  for (size_t i = 0; i < command_intefaces.names.size(); ++i)
  {
    EXPECT_EQ(command_intefaces.names[i], joint_name_ + "/" + command_interface_names_[i]);
  }

  auto state_intefaces = controller_->state_interface_configuration();
  ASSERT_EQ(state_intefaces.names.size(), joint_state_values_.size());
  for (size_t i = 0; i < state_intefaces.names.size(); ++i)
  {
    EXPECT_EQ(state_intefaces.names[i], joint_name_ + "/" + state_interface_names_[i]);
  }
}

TEST_F(CanopenProxyControllerTest, activate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // check that the message is reset
  auto msg = *(controller_->input_cmd_.readFromNonRT());
  EXPECT_EQ(msg, nullptr);
}

TEST_F(CanopenProxyControllerTest, update_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(CanopenProxyControllerTest, deactivate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(CanopenProxyControllerTest, reactivate_success)
{
  SetUpController();

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  const auto tpdo_data_initial =
    controller_->command_interfaces_[CommandInterfaces::TPDO_DATA].get_optional<double>();
  ASSERT_TRUE(tpdo_data_initial);
  ASSERT_DOUBLE_EQ(*tpdo_data_initial, 101.101);
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  const auto tpdo_data_after_deactivate =
    controller_->command_interfaces_[CommandInterfaces::TPDO_DATA].get_optional<double>();
  ASSERT_TRUE(tpdo_data_after_deactivate);
  ASSERT_TRUE(std::isnan(*tpdo_data_after_deactivate));
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  const auto tpdo_data_after_activate =
    controller_->command_interfaces_[CommandInterfaces::TPDO_DATA].get_optional<double>();
  ASSERT_TRUE(tpdo_data_after_activate);
  ASSERT_TRUE(std::isnan(*tpdo_data_after_activate));

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(CanopenProxyControllerTest, test_sequence_configure_activate)
{
  SetUpController();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
}

TEST_F(CanopenProxyControllerTest, test_update_logic_fast)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // set command statically as value for good type
  std::shared_ptr<ControllerCommandMsg> msg = std::make_shared<ControllerCommandMsg>();
  msg->index = 0u;
  msg->subindex = 0u;
  msg->data = 0u;

  controller_->input_cmd_.writeFromNonRT(msg);

  ASSERT_EQ(
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);
}

TEST_F(CanopenProxyControllerTest, nmt_service_answers_when_interfaces_are_released)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  // the base on_configure: the testable one puts the subscription into a wait set, which the
  // executor would then refuse
  ASSERT_EQ(
    controller_->CanopenProxyController::on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);
  controller_->release_interfaces();

  for (const auto * service : {"nmt_start_node", "nmt_reset_node"})
  {
    auto client = service_caller_node_->create_client<ControllerModeSrvType>(
      std::string("/test_canopen_ros2_controllers/") + service);
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(1))) << service;
    auto future = client->async_send_request(std::make_shared<ControllerModeSrvType::Request>());
    ASSERT_EQ(
      executor.spin_until_future_complete(future, std::chrono::seconds(1)),
      rclcpp::FutureReturnCode::SUCCESS)
      << service;
    EXPECT_FALSE(future.get()->success) << service;
  }
}

// The CiA 402 trigger services exist from on_init(), so they can be called on a loaded controller
// that never got its command interfaces.
TEST_F(CanopenProxyControllerTest, cia402_trigger_service_answers_while_inactive)
{
  canopen_ros2_controllers::Cia402DeviceController cia402_controller;
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_cia402_device_controller";
  ASSERT_EQ(cia402_controller.init(params), controller_interface::return_type::OK);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(cia402_controller.get_node()->get_node_base_interface());
  executor.add_node(service_caller_node_->get_node_base_interface());

  auto client = service_caller_node_->create_client<std_srvs::srv::Trigger>(
    "/test_cia402_device_controller/init");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(1)));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(
    executor.spin_until_future_complete(future, std::chrono::seconds(1)),
    rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(future.get()->success);
}

TEST_F(CanopenProxyControllerTest, pdo_data_keeps_int32_bits)
{
  SetUpController();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_->get_node()->get_node_base_interface());

  // the base on_configure: the testable one puts the subscription into a wait set, which the
  // executor would then refuse
  ASSERT_EQ(
    controller_->CanopenProxyController::on_configure(rclcpp_lifecycle::State()), NODE_SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), NODE_SUCCESS);

  // RPDO: CanopenSystem decodes rpdo/data as int32_t
  // without the fix this fails on aarch64 or with -fsanitize=float-cast-overflow only:
  // x86-64 happens to give the same bits for the undefined double to uint32 cast
  ASSERT_TRUE(state_itfs_[2]->set_value(-1000.0));
  rclcpp::Node sub_node("test_rpdo_subscription_node");
  auto subscription = sub_node.create_subscription<ControllerCommandMsg>(
    "/test_canopen_ros2_controllers/rpdo", 10, [](ControllerCommandMsg::ConstSharedPtr) {});
  rclcpp::WaitSet wait_set;
  wait_set.add_subscription(subscription);
  // on_configure publishes an initial message with data 0 from the publisher thread;
  // it can still arrive here, so take messages until the one from update() is there
  ControllerCommandMsg rpdo;
  rclcpp::MessageInfo info;
  for (int i = 0; i < 50 && rpdo.data != 0xFFFFFC18u; ++i)
  {
    controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01));
    if (wait_set.wait(std::chrono::milliseconds(10)).kind() == rclcpp::WaitResultKind::Ready)
    {
      subscription->take(rpdo, info);
    }
  }
  EXPECT_EQ(rpdo.data, 0xFFFFFC18u);

  // TPDO: CanopenSystem encodes tpdo/data as int32_t
  auto tpdo_publisher = command_publisher_node_->create_publisher<ControllerCommandMsg>(
    "/test_canopen_ros2_controllers/tpdo", rclcpp::SystemDefaultsQoS());
  ControllerCommandMsg tpdo;
  tpdo.index = 0x607A;
  tpdo.data = 0xFFFFFC18u;
  std::optional<double> tpdo_data;
  for (int i = 0; i < 100 && !(tpdo_data && *tpdo_data == -1000.0); ++i)
  {
    tpdo_publisher->publish(tpdo);
    executor.spin_some();
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);
    tpdo_data = command_itfs_[2]->get_optional<double>();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(tpdo_data);
  EXPECT_DOUBLE_EQ(*tpdo_data, -1000.0);
}
