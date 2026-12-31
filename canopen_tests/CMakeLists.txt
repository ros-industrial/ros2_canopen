cmake_minimum_required(VERSION 3.10)
project(canopen_tests)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(lely_core_libraries REQUIRED)


generate_dcf(simple)
generate_dcf(canopen_system)
cogen_dcf(cia402_system)
cogen_dcf(cia402_namespaced_system)
cogen_dcf(cia402)
generate_dcf(cia402_lifecycle)
cogen_dcf(cia402_diagnostics)
generate_dcf(simple_lifecycle)
cogen_dcf(simple_diagnostics)
generate_dcf(robot_control)

install(DIRECTORY
  launch rviz urdf launch_tests
  DESTINATION share/${PROJECT_NAME}
)



if(BUILD_TESTING)
  if(CANOPEN_ENABLED)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(launch_tests/test_fake_cia402_csp.py)
    add_launch_test(launch_tests/test_proxy_driver.py)
    add_launch_test(launch_tests/test_fake_cia402_pv.py)
    add_launch_test(launch_tests/test_fake_cia402_fault.py)
    add_launch_test(launch_tests/test_proxy_lifecycle_driver.py)
    add_launch_test(launch_tests/test_fake_cia402_csv.py)
    add_launch_test(launch_tests/test_fake_cia402_quick_stop.py)
    add_launch_test(launch_tests/test_heartbeat_timeout.py TIMEOUT 120)
    add_launch_test(launch_tests/test_robot_system_heartbeat_timeout.py TIMEOUT 120)
    add_launch_test(launch_tests/test_canopen_system.py TIMEOUT 120)
    add_launch_test(launch_tests/test_cia402_system.py TIMEOUT 120)
    add_launch_test(launch_tests/test_robot_control.py TIMEOUT 120)
  endif()
endif()

ament_package()
