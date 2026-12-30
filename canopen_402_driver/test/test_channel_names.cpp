#include <gtest/gtest.h>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include "canopen_402_driver/node_interfaces/node_canopen_402_driver.hpp"

class ChannelNames : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  // Runs init() and configure() of a 402 driver with the given extra config lines
  void configure(const std::string & extra_config)
  {
    node_ = std::make_shared<rclcpp::Node>("cia402");
    driver_ = std::make_shared<ros2_canopen::node_interfaces::NodeCanopen402Driver<rclcpp::Node>>(
      node_.get());
    auto iface =
      std::static_pointer_cast<ros2_canopen::node_interfaces::NodeCanopenDriverInterface>(driver_);
    iface->init();
    node_->set_parameter(rclcpp::Parameter("container_name", "none"));
    node_->set_parameter(rclcpp::Parameter("node_id", 1));
    node_->set_parameter(rclcpp::Parameter("non_transmit_timeout", 100));
    node_->set_parameter(rclcpp::Parameter(
      "config",
      "node_id: 1\ndriver: \"ros2_canopen::Cia402Driver\"\npackage: \"canopen_402_driver\"\n"
      "dcf: \"simple.eds\"\ndcf_path: \"\"\n" +
        extra_config));
    iface->configure();
  }

  bool has_service(const std::string & name)
  {
    return node_->get_service_names_and_types().count(name) > 0;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ros2_canopen::node_interfaces::NodeCanopen402Driver<rclcpp::Node>> driver_;
};

TEST_F(ChannelNames, single_channel_uses_node_name)
{
  ASSERT_NO_THROW(configure(""));
  EXPECT_TRUE(has_service("/cia402/init"));
}

TEST_F(ChannelNames, configured_names_are_used)
{
  ASSERT_NO_THROW(configure("num_channels: 2\nchannel_names: [left, right]\n"));
  EXPECT_TRUE(has_service("/left/init"));
  EXPECT_TRUE(has_service("/right/init"));
}

TEST_F(ChannelNames, missing_names_get_valid_defaults)
{
  ASSERT_NO_THROW(configure("num_channels: 2\n"));
  EXPECT_TRUE(has_service("/cia402/ch0/init"));
  EXPECT_TRUE(has_service("/cia402/ch1/init"));
}

TEST_F(ChannelNames, partly_missing_names_get_valid_defaults)
{
  ASSERT_NO_THROW(configure("num_channels: 2\nchannel_names: [left]\n"));
  EXPECT_TRUE(has_service("/left/init"));
  EXPECT_TRUE(has_service("/cia402/ch1/init"));
}
