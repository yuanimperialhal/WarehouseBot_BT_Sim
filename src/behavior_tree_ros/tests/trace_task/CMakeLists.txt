cmake_minimum_required(VERSION 3.16)
project(trace_task_tests LANGUAGES CXX)

find_package(behaviortree_cpp_v3 CONFIG REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcutils REQUIRED)

# If archived in src/tests/trace_task, this default resolves to the real src/.
# For an independent /tmp build, provide -DTRACE_TASK_SOURCE_DIR=/path/to/src.
set(TRACE_TASK_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../include/behavior_tree_ros" CACHE PATH
    "Directory containing the real learner trace_task.hpp")
if(NOT EXISTS "${TRACE_TASK_SOURCE_DIR}/trace_task.hpp")
  message(FATAL_ERROR "Set TRACE_TASK_SOURCE_DIR to the directory containing trace_task.hpp")
endif()

add_executable(test_trace_task ../test_trace_task.cpp)
target_compile_features(test_trace_task PRIVATE cxx_std_17)
target_compile_options(test_trace_task PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(test_trace_task PRIVATE "${TRACE_TASK_SOURCE_DIR}")
target_link_libraries(test_trace_task PRIVATE
  BT::behaviortree_cpp_v3 rclcpp::rclcpp rcutils::rcutils)

enable_testing()
foreach(scenario
    success_passthrough
    failure_passthrough
    running_single_start
    halt_propagation_reset
    restart_after_terminal
    restart_after_halt
    rejects_idle)
  add_test(NAME trace_task_${scenario} COMMAND test_trace_task ${scenario})
  set_tests_properties(trace_task_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
