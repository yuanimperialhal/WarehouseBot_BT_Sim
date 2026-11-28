#pragma once

#include <string>
#include <vector>
#include <behaviortree_cpp_v3/basic_types.h>
#include <behaviortree_cpp_v3/blackboard.h>

using namespace std;

string saveMissionReport(BT::NodeStatus status,
                             const BT::Blackboard::Ptr& blackboard,
                             const std::string& folder);

// Ordered evidence for the configurable central inspection route. The original
// two-point report function above remains available to the standalone runner.
std::string saveRouteMissionReport(BT::NodeStatus status,
                                  const std::string& task_id,
                                  const std::vector<std::string>& route,
                                  const std::vector<std::string>& photos,
                                  const std::string& folder);
