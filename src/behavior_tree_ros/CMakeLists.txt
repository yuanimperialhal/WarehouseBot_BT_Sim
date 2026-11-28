cmake_minimum_required(VERSION 3.16)
project(behavior_tree_ros LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED CONFIG)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

# The inspection runner and the transport runner use the same Nav2 action node.
add_library(move_robot SHARED src/move_robot.cpp)
target_compile_features(move_robot PUBLIC cxx_std_17)
target_include_directories(move_robot PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(move_robot PUBLIC
  BT::behaviortree_cpp_v3
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp)
install(TARGETS move_robot EXPORT export_move_robot
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES include/${PROJECT_NAME}/move_robot.hpp DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_move_robot HAS_LIBRARY_TARGET)
ament_export_dependencies(behaviortree_cpp_v3 rclcpp rclcpp_action nav2_msgs)

# Reuse the original inspection node implementations in both course runner and
# the central task server. This only changes their build/link organization.
add_library(inspection_nodes SHARED src/check_station.cpp src/take_photo.cpp src/mission_report.cpp)
target_compile_features(inspection_nodes PUBLIC cxx_std_17)
target_include_directories(inspection_nodes PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(inspection_nodes PUBLIC
  BT::behaviortree_cpp_v3 rclcpp::rclcpp
  std_srvs::std_srvs__rosidl_typesupport_cpp
  sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  cv_bridge::cv_bridge opencv_imgcodecs)
install(TARGETS inspection_nodes EXPORT export_inspection_nodes
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(FILES
  include/${PROJECT_NAME}/check_station.hpp
  include/${PROJECT_NAME}/take_photo.hpp
  include/${PROJECT_NAME}/mission_report.hpp
  include/${PROJECT_NAME}/trace_task.hpp
  DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_inspection_nodes HAS_LIBRARY_TARGET)
ament_export_dependencies(std_srvs sensor_msgs cv_bridge OpenCV)

add_executable(ros_tree src/main.cpp)
target_compile_features(ros_tree PRIVATE cxx_std_17)
target_link_libraries(ros_tree PRIVATE
  move_robot
  inspection_nodes
  BT::behaviortree_cpp_v3
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  nav2_msgs::nav2_msgs__rosidl_typesupport_cpp
  std_msgs::std_msgs__rosidl_typesupport_cpp
  std_srvs::std_srvs__rosidl_typesupport_cpp
  cv_bridge::cv_bridge
  opencv_imgcodecs
)

install(TARGETS ros_tree DESTINATION lib/${PROJECT_NAME})

# Lesson 22: learner-created executor/callback-group experiment.
# The source is added by the learner; existing targets remain buildable meanwhile.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/executor_lab.cpp")
  add_executable(executor_lab src/executor_lab.cpp)
  target_compile_features(executor_lab PRIVATE cxx_std_17)
  target_link_libraries(executor_lab PRIVATE rclcpp::rclcpp)
  install(TARGETS executor_lab DESTINATION lib/${PROJECT_NAME})
endif()

install(FILES trees/main_tree.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tests/mock_station.py DESTINATION lib/${PROJECT_NAME} RENAME mock_station)
install(PROGRAMS tests/mock_navigation.py DESTINATION lib/${PROJECT_NAME} RENAME mock_navigation)

install(PROGRAMS tests/bt_scene_observer.py DESTINATION lib/${PROJECT_NAME} RENAME bt_scene_observer)
install(FILES tests/scene_state.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tests/scene_control.py DESTINATION lib/${PROJECT_NAME} RENAME scene_control)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_executable(test_take_photo tests/test_take_photo.cpp src/take_photo.cpp)
  target_compile_features(test_take_photo PRIVATE cxx_std_17)
  target_include_directories(test_take_photo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME})
  target_link_libraries(test_take_photo PRIVATE
    BT::behaviortree_cpp_v3
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    cv_bridge::cv_bridge
    opencv_imgcodecs
  )
  set(photo_test_domain 201)
  foreach(scenario success missing stale invalid_folder restart)
    add_test(NAME ros_photo_${scenario} COMMAND $<TARGET_FILE:test_take_photo> ${scenario})
    set_tests_properties(ros_photo_${scenario} PROPERTIES
      TIMEOUT 12
      ENVIRONMENT "ROS_DOMAIN_ID=${photo_test_domain};ROS_LOCALHOST_ONLY=1"
    )
    math(EXPR photo_test_domain "${photo_test_domain} + 1")
  endforeach()
  add_test(NAME scene_log_states
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_scene_state.py)
  add_test(NAME scene_control_cancel
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_scene_control.py)
  if(TARGET executor_lab)
    foreach(mode single multi_same multi_split invalid)
      add_test(NAME ros_executor_${mode}
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_executor_lab.py
          $<TARGET_FILE:executor_lab> ${mode})
      set_tests_properties(ros_executor_${mode} PROPERTIES TIMEOUT 15)
    endforeach()
  endif()
  foreach(scenario completed interrupted)
    add_test(NAME ros_timer_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_timer.py
        $<TARGET_FILE:ros_tree> ${scenario}
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation)
    set_tests_properties(ros_timer_${scenario} PROPERTIES TIMEOUT 35)
  endforeach()
  foreach(scenario waiting low stale negative above100 nan)
    add_test(NAME ros_battery_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_timer.py
        $<TARGET_FILE:ros_tree> ${scenario}
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation)
    set_tests_properties(ros_battery_${scenario} PROPERTIES TIMEOUT 35)
  endforeach()
  foreach(scenario ready rejected unavailable timeout low interrupted)
    add_test(NAME ros_service_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_service.py
        $<TARGET_FILE:ros_tree>
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_station
        ${scenario}
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation)
    set_tests_properties(ros_service_${scenario} PROPERTIES TIMEOUT 40)
  endforeach()
  foreach(scenario success rejected aborted unavailable low timeout)
    add_test(NAME ros_action_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_action.py
        $<TARGET_FILE:ros_tree>
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation
        ${scenario})
    set_tests_properties(ros_action_${scenario} PROPERTIES TIMEOUT 45)
  endforeach()
  foreach(scenario success outbound_aborted cancel_outbound cancel_return)
    add_test(NAME ros_round_trip_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_round_trip.py
        $<TARGET_FILE:ros_tree>
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation
        ${scenario})
    set_tests_properties(ros_round_trip_${scenario} PROPERTIES TIMEOUT 45)
  endforeach()
  foreach(scenario confirmed rejected timeout late_accept late_success sigterm)
    add_test(NAME ros_cancel_${scenario}
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros_cancel.py
        $<TARGET_FILE:ros_tree>
        ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mock_navigation
        ${scenario})
    set_tests_properties(ros_cancel_${scenario} PROPERTIES TIMEOUT 25)
  endforeach()
endif()

ament_package()
