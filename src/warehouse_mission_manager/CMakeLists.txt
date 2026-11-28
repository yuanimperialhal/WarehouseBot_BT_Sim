cmake_minimum_required(VERSION 3.16)
project(warehouse_mission_manager LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(behavior_tree_ros REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED CONFIG)
find_package(ament_index_cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Transport.action"
  "srv/SetTransportPaused.srv"
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(mission_manager src/main.cpp)
target_compile_features(mission_manager PRIVATE cxx_std_17)
target_include_directories(mission_manager PRIVATE include)

add_executable(transport_server src/transport_server.cpp)
target_compile_features(transport_server PRIVATE cxx_std_17)
target_compile_options(transport_server PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(transport_server PRIVATE include)
ament_target_dependencies(transport_server rclcpp rclcpp_action std_msgs std_srvs rcl_interfaces)
target_link_libraries(transport_server
  "${cpp_typesupport_target}"
  behavior_tree_ros::move_robot
  behavior_tree_ros::inspection_nodes
  BT::behaviortree_cpp_v3
  ament_index_cpp::ament_index_cpp)
install(DIRECTORY trees/ DESTINATION share/${PROJECT_NAME}/trees OPTIONAL)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(TARGETS mission_manager transport_server
  DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_executable(test_task_types tests/test_task_types.cpp)
  target_compile_features(test_task_types PRIVATE cxx_std_17)
  target_include_directories(test_task_types PRIVATE include)
  add_test(NAME unified_task_types COMMAND test_task_types)
  foreach(case
      user_station_mapping_route_and_paths
      duplicate_yaml_keys_rejected
      invalid_station_names_and_empty_mapping_rejected
      non_numeric_non_finite_and_malformed_points_rejected
      route_validation_and_repeated_visits
      old_custom_config_remains_usable
      scene_receives_the_same_station_coordinates
      marker_labels_and_positions_follow_parameters)
    add_test(NAME project_config_${case}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_project_config.py
        ProjectConfigTests.test_${case})
    set_tests_properties(project_config_${case} PROPERTIES TIMEOUT 10)
  endforeach()
endif()
ament_package()
