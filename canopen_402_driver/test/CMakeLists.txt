ament_add_gtest(test_input_checks
test_input_checks.cpp
)
target_link_libraries(test_input_checks
  node_canopen_cia402_driver
)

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

ament_add_gtest(test_command402 test_command402.cpp)
target_link_libraries(test_command402 lely_motion_controller_bridge)
# Bus with one drive whose controlword and statusword are PDO-mapped, for the Motor402 tests.
set(motor402_dir ${CMAKE_CURRENT_BINARY_DIR}/motor402)
add_custom_command(
  OUTPUT ${motor402_dir}/master.dcf
  COMMAND ${CMAKE_COMMAND} -E make_directory ${motor402_dir}
  COMMAND dcfgen -d ${motor402_dir}/ -rS bus.yml
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/motor402
  DEPENDS motor402/bus.yml motor402/drive.eds
)
add_custom_target(test_command402_dcf DEPENDS ${motor402_dir}/master.dcf)
add_dependencies(test_command402 test_command402_dcf)
target_compile_definitions(test_command402 PRIVATE
  MOTOR402_MASTER_DCF="${motor402_dir}/master.dcf"
  MOTOR402_DRIVE_EDS="${CMAKE_CURRENT_SOURCE_DIR}/motor402/drive.eds"
)
