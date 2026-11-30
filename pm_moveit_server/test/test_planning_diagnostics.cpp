#include "pm_moveit_server/planning_diagnostics.hpp"

#include <gtest/gtest.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace
{
using pm_moveit_server::PlanningDiagnostics;
using Error = moveit::core::MoveItErrorCode;

class PlanningDiagnosticsTest : public testing::Test
{
protected:
  void SetUp() override
  {
    auto urdf = urdf::parseURDF(R"(
      <robot name="test_robot">
        <link name="base">
          <collision><geometry><box size="1 1 1"/></geometry></collision>
        </link>
        <link name="tool">
          <collision><geometry><box size="1 1 1"/></geometry></collision>
        </link>
        <joint name="slide" type="prismatic">
          <parent link="base"/><child link="tool"/><axis xyz="1 0 0"/>
          <limit lower="-10" upper="10" effort="1" velocity="1"/>
        </joint>
      </robot>)");
    ASSERT_TRUE(urdf);
    auto srdf = std::make_shared<srdf::Model>();
    ASSERT_TRUE(srdf->initString(*urdf, R"(
      <robot name="test_robot"><group name="arm"><joint name="slide"/></group></robot>)"));
    model_ = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    start_ = std::make_shared<moveit::core::RobotState>(model_);
    start_->setToDefaultValues();
    start_->setVariablePosition("slide", 3.0);
    start_->update();
  }

  moveit_msgs::msg::CollisionObject box(const std::string &name, double x,
                                       const std::string &frame = "base")
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = frame;
    object.id = name;
    object.operation = object.ADD;
    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = primitive.BOX;
    primitive.dimensions = {0.5, 0.5, 0.5};
    object.primitives.push_back(primitive);
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    pose.position.x = x;
    object.primitive_poses.push_back(pose);
    return object;
  }

  std::string report(double target, int error = Error::PLANNING_FAILED)
  {
    const std::vector<double> goal{target};
    return PlanningDiagnostics::describeSceneFailure(Error(error), *scene_, "arm", start_, &goal);
  }

  moveit::core::RobotModelPtr model_;
  planning_scene::PlanningScenePtr scene_;
  moveit::core::RobotStatePtr start_;
};

TEST_F(PlanningDiagnosticsTest, ReportsSelfCollisionAtGoal)
{
  const auto message = report(0.0, Error::GOAL_IN_COLLISION);
  EXPECT_NE(message.find("GOAL_IN_COLLISION"), std::string::npos);
  EXPECT_NE(message.find("Goal collision: [base <-> tool]"), std::string::npos);
  EXPECT_EQ(message.find("Start collision:"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, ReportsCapturedStartRatherThanSceneJointPositions)
{
  start_->setVariablePosition("slide", 0.0);
  scene_->getCurrentStateNonConst().setVariablePosition("slide", 5.0);
  const auto message = report(3.0, Error::START_STATE_IN_COLLISION);
  EXPECT_NE(message.find("Start collision: [base <-> tool]"), std::string::npos);
  EXPECT_EQ(message.find("Goal collision:"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, ReportsWorldCollisionAndRespectsAllowedCollisionMatrix)
{
  ASSERT_TRUE(scene_->processCollisionObjectMsg(box("obstacle", 4.0)));
  EXPECT_NE(report(4.0).find("[obstacle <-> tool]"), std::string::npos);
  scene_->getAllowedCollisionMatrixNonConst().setEntry("tool", "obstacle", true);
  EXPECT_NE(report(4.0).find("No start or goal collision detected"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, RetainsAttachedBodiesFromActiveScene)
{
  ASSERT_TRUE(scene_->processCollisionObjectMsg(box("obstacle", 4.0)));
  moveit_msgs::msg::AttachedCollisionObject payload;
  payload.link_name = "tool";
  payload.touch_links = {"tool"};
  payload.object = box("payload", 1.0, "tool");
  ASSERT_TRUE(scene_->processAttachedCollisionObjectMsg(payload));
  EXPECT_NE(report(3.0).find("[obstacle <-> payload]"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, ReportsEachPairOnceBeyondOldTenContactLimit)
{
  for (int i = 0; i < 12; ++i)
    ASSERT_TRUE(scene_->processCollisionObjectMsg(box("obstacle_" + std::to_string(i), 4.0)));
  const auto message = report(4.0);
  for (int i = 0; i < 12; ++i)
  {
    const auto pair = "[obstacle_" + std::to_string(i) + " <-> tool]";
    const auto first = message.find(pair);
    ASSERT_NE(first, std::string::npos);
    EXPECT_EQ(message.find(pair, first + pair.size()), std::string::npos);
  }
}

TEST_F(PlanningDiagnosticsTest, PreservesNonCollisionErrorWithoutInventingCause)
{
  const auto message = report(4.0, Error::TIMED_OUT);
  EXPECT_NE(message.find("TIMED_OUT, code -6"), std::string::npos);
  EXPECT_NE(message.find("No start or goal collision detected"), std::string::npos);
  EXPECT_NE(message.find("intermediate planner states are unavailable"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, OrientationGoalReportsStartAndExplainsMissingGoal)
{
  start_->setVariablePosition("slide", 0.0);
  const auto message = PlanningDiagnostics::describeSceneFailure(
      Error(Error::PLANNING_FAILED), *scene_, "arm", start_);
  EXPECT_NE(message.find("Start collision: [base <-> tool]"), std::string::npos);
  EXPECT_NE(message.find("orientation constraints do not define a unique joint state"), std::string::npos);
}

TEST_F(PlanningDiagnosticsTest, HandlesUnavailableStartAndInvalidTargets)
{
  const auto no_start = PlanningDiagnostics::describeSceneFailure(
      Error(Error::PLANNING_FAILED), *scene_, "arm", nullptr);
  EXPECT_NE(no_start.find("planning start state was not captured"), std::string::npos);
  const std::vector<double> invalid_goal{1.0, 2.0};
  const auto invalid = PlanningDiagnostics::describeSceneFailure(
      Error(Error::PLANNING_FAILED), *scene_, "arm", start_, &invalid_goal);
  EXPECT_NE(invalid.find("target joint count does not match"), std::string::npos);
  const auto unknown_group = PlanningDiagnostics::describeSceneFailure(
      Error(Error::PLANNING_FAILED), *scene_, "unknown", start_);
  EXPECT_NE(unknown_group.find("unknown planning group"), std::string::npos);
}
}  // namespace
