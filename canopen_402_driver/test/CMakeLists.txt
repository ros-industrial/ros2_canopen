ament_add_gtest(test_input_checks
test_input_checks.cpp
)
target_link_libraries(test_input_checks
  node_canopen_cia402_driver
)

ament_add_gtest(test_profiled_position_mode
test_profiled_position_mode.cpp
)
target_link_libraries(test_profiled_position_mode
  node_canopen_cia402_driver
)
file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/master.dcf ${CMAKE_CURRENT_SOURCE_DIR}/target_position.eds
  DESTINATION ${CMAKE_CURRENT_BINARY_DIR})

ament_add_gtest(test_driver_component
test_driver_component.cpp
)
target_include_directories(test_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)
target_link_libraries(test_driver_component
  ${canopen_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
  canopen_base_driver::base_driver
  canopen_base_driver::lely_driver_bridge
  canopen_base_driver::lifecycle_base_driver
  canopen_base_driver::node_canopen_base_driver
  canopen_core::device_container
  canopen_core::node_canopen_driver
  canopen_core::node_canopen_master
  canopen_proxy_driver::lifecycle_proxy_driver
  canopen_proxy_driver::node_canopen_proxy_driver
  canopen_proxy_driver::proxy_driver
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_components::component_manager
  rclcpp_lifecycle::rclcpp_lifecycle
  sensor_msgs::sensor_msgs_library
)
