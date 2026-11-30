#include "pm_moveit_server/planning_diagnostics.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <future>
#include <set>
#include <utility>

namespace pm_moveit_server
{
PlanningDiagnostics::PlanningDiagnostics(const rclcpp::Node::SharedPtr &node)
{
  // Service callbacks wait for this client, so its response must run independently.
  callback_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  scene_client_ = node->create_client<moveit_msgs::srv::GetPlanningScene>(
      "get_planning_scene", rmw_qos_profile_services_default, callback_group_);
}

std::string PlanningDiagnostics::failurePrefix(const moveit::core::MoveItErrorCode &error)
{
  return "Planning failed [" + moveit::core::error_code_to_string(error) +
         ", code " + std::to_string(error.val) + "].";
}

std::string PlanningDiagnostics::describeFailure(const moveit::core::MoveItErrorCode &error,
                                                const moveit::core::RobotModelConstPtr &model,
                                                const std::string &group,
                                                const moveit::core::RobotStatePtr &start,
                                                const std::vector<double> *target)
{
  using namespace std::chrono_literals;
  const auto prefix = failurePrefix(error);
  try
  {
    if (!scene_client_->wait_for_service(200ms))
      return prefix + " Collision diagnostics unavailable: planning scene service is unavailable.";

    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    request->components.components = Components::SCENE_SETTINGS | Components::ROBOT_STATE |
        Components::ROBOT_STATE_ATTACHED_OBJECTS | Components::WORLD_OBJECT_GEOMETRY |
        Components::OCTOMAP | Components::TRANSFORMS | Components::ALLOWED_COLLISION_MATRIX |
        Components::LINK_PADDING_AND_SCALING;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(1s) != std::future_status::ready)
    {
      scene_client_->remove_pending_request(future);
      return prefix + " Collision diagnostics unavailable: planning scene request timed out.";
    }

    planning_scene::PlanningScene scene(model);
    if (!scene.setPlanningSceneMsg(future.get()->scene))
      return prefix + " Collision diagnostics unavailable: could not load the active planning scene.";
    return describeSceneFailure(error, scene, group, start, target);
  }
  catch (const std::exception &exception)
  {
    return prefix + " Collision diagnostics unavailable: " + exception.what();
  }
}

std::string PlanningDiagnostics::describeContacts(const planning_scene::PlanningScene &scene,
                                                 moveit::core::RobotState &state,
                                                 const std::string &group,
                                                 const std::string &label)
{
  collision_detection::CollisionRequest request;
  request.group_name = group;
  request.contacts = true;
  request.max_contacts = 1000;
  request.max_contacts_per_pair = 1;
  collision_detection::CollisionResult result;
  // Includes self, world, and attached-object collisions, respecting the scene's ACM.
  state.update();
  scene.checkCollision(request, result, state);
  if (!result.collision)
    return "";

  std::set<std::pair<std::string, std::string>> pairs;
  for (const auto &contact : result.contacts)
  {
    const auto &a = contact.first.first;
    const auto &b = contact.first.second;
    pairs.emplace(std::min(a, b), std::max(a, b));
  }
  std::string message = " " + label + " collision:";
  for (const auto &pair : pairs)
    message += " [" + pair.first + " <-> " + pair.second + "]";
  if (pairs.empty())
    message += " component names unavailable from collision detector";
  if (result.contact_count >= request.max_contacts)
    message += " (contact limit reached; additional pairs may exist)";
  return message + ".";
}

std::string PlanningDiagnostics::describeSceneFailure(const moveit::core::MoveItErrorCode &error,
                                                     const planning_scene::PlanningScene &scene,
                                                     const std::string &group,
                                                     const moveit::core::RobotStatePtr &start,
                                                     const std::vector<double> *target)
{
  auto message = failurePrefix(error);
  const auto *jmg = scene.getRobotModel()->getJointModelGroup(group);
  if (!jmg)
    return message + " Collision diagnostics unavailable: unknown planning group '" + group + "'.";
  if (!start)
    return message + " Collision diagnostics unavailable: planning start state was not captured.";

  // Retain attached bodies from the active scene, using the joints captured before planning.
  moveit::core::RobotState state(scene.getCurrentState());
  state.setVariablePositions(start->getVariablePositions());
  const auto start_contacts = describeContacts(scene, state, group, "Start");
  message += start_contacts;
  std::string goal_contacts;
  if (target && target->size() == jmg->getVariableCount())
  {
    state.setJointGroupPositions(jmg, *target);
    goal_contacts = describeContacts(scene, state, group, "Goal");
    message += goal_contacts;
    if (start_contacts.empty() && goal_contacts.empty())
      message += " No start or goal collision detected; intermediate planner states are unavailable.";
  }
  else
  {
    if (start_contacts.empty())
      message += " No start collision detected.";
    message += target ? " Goal collision check unavailable: target joint count does not match planning group." :
                        " Goal collision check unavailable: orientation constraints do not define a unique joint state.";
  }
  return message;
}
}  // namespace pm_moveit_server
