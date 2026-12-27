cmake_minimum_required(VERSION 3.10)
project(canopen_fake_slaves)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(lely_core_libraries REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)

add_library(
  motion_generator
  SHARED
  "src/motion_generator.cpp"
)
target_compile_features(motion_generator  PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(motion_generator  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)


add_executable(
  basic_slave_node
  "src/basic_slave.cpp"
)

target_compile_features(basic_slave_node  PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(basic_slave_node  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${lely_core_libraries_INCLUDE_DIRS}
)
target_link_libraries(basic_slave_node PUBLIC
  ${lely_core_libraries_LIBRARIES}
  ${lifecycle_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)


add_executable(
  cia402_slave_node
  "src/cia402_slave.cpp"
)
target_compile_features(cia402_slave_node  PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(cia402_slave_node  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${lely_core_libraries_INCLUDE_DIRS}
)
target_link_libraries(cia402_slave_node PUBLIC
  ${lely_core_libraries_LIBRARIES}
  ${lifecycle_msgs_TARGETS}
  motion_generator
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_srvs_TARGETS}
)

install(TARGETS motion_generator
  DESTINATION lib)

install(TARGETS basic_slave_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS cia402_slave_node
DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch/
)

install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config/
)

install(DIRECTORY
  include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_generator test/test_motion_generator.cpp)
  target_link_libraries(test_motion_generator motion_generator)
endif()

ament_export_include_directories(
  include
)

ament_export_dependencies(
  lely_core_libraries
  lifecycle_msgs
  rclcpp
  rclcpp_lifecycle
  std_srvs
)

ament_package()
