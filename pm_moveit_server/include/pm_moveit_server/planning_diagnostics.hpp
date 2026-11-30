#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/utils/moveit_error_code.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

namespace pm_moveit_server
{
// Fetches the planner's scene only on failure. The node's executor must be spinning.
class PlanningDiagnostics
{
public:
  explicit PlanningDiagnostics(const rclcpp::Node::SharedPtr &node);

  std::string describeFailure(const moveit::core::MoveItErrorCode &error,
                              const moveit::core::RobotModelConstPtr &model,
                              const std::string &group,
                              const moveit::core::RobotStatePtr &start,
                              const std::vector<double> *target = nullptr);

  // Separate from scene transport so collision reporting can be tested offline.
  static std::string describeSceneFailure(const moveit::core::MoveItErrorCode &error,
                                          const planning_scene::PlanningScene &scene,
                                          const std::string &group,
                                          const moveit::core::RobotStatePtr &start,
                                          const std::vector<double> *target = nullptr);

private:
  static std::string failurePrefix(const moveit::core::MoveItErrorCode &error);
  static std::string describeContacts(const planning_scene::PlanningScene &scene,
                                      moveit::core::RobotState &state,
                                      const std::string &group,
                                      const std::string &label);

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
};
}  // namespace pm_moveit_server
