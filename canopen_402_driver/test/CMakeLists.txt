ament_add_gtest(test_driver_component
test_driver_component.cpp
)
ament_target_dependencies(test_driver_component
  ${dependencies}
)
target_include_directories(test_driver_component PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include/
)

ament_add_gtest(test_channel_names
test_channel_names.cpp
)
target_link_libraries(test_channel_names
  node_canopen_cia402_driver
)
