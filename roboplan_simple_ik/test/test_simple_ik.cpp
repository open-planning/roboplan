#include <gtest/gtest.h>
#include <memory>
#include <stdexcept>
#include <vector>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/types.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_simple_ik/simple_ik.hpp>

namespace roboplan {

constexpr auto kGroupName = "arm";
constexpr auto kBaseFrame = "base";
constexpr auto kTipFrame = "tool0";

// The solver's default time budget is too tight to reliably converge on a slow
// or loaded machine (e.g. a debug CI build), so give it generous headroom.
constexpr double kMaxSolveTime = 1.0;

class RoboPlanSimpleIkTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const auto urdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.urdf";
    const auto srdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.srdf";
    const std::vector<std::filesystem::path> package_paths = {
        example_models::get_package_share_dir()};
    const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
    scene = std::make_shared<Scene>("test_scene", description);
    if (const auto imported = scene->importSrdf(loadTextFile(srdf_path)); !imported) {
      throw std::runtime_error(imported.error());
    }
  }

  // Builds a goal pose by running forward kinematics on a known configuration.
  CartesianConfiguration reachableGoal() const {
    const Eigen::VectorXd q_group{{0.0, -1.0, 1.0, -1.5, -1.5, 0.0}};
    const auto q = scene->toFullJointPositions(kGroupName, q_group);
    CartesianConfiguration goal;
    goal.base_frame = kBaseFrame;
    goal.tip_frame = kTipFrame;
    goal.tform = scene->forwardKinematics(q, kTipFrame, kBaseFrame);
    return goal;
  }

public:
  // No default constructors, so must be pointers.
  std::shared_ptr<Scene> scene;
};

TEST_F(RoboPlanSimpleIkTest, SolveIk) {
  // Happy path: solve for a reachable target.
  SimpleIkOptions options;
  options.group_name = kGroupName;
  options.max_time = kMaxSolveTime;
  auto ik = std::make_unique<SimpleIk>(scene, options);
  ik->setRngSeed(286);

  const auto goal = reachableGoal();
  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);

  JointConfiguration solution;
  ASSERT_TRUE(ik->solveIk(goal, start, solution));

  // The solution must actually reach the goal pose.
  const auto q_solution = scene->toFullJointPositions(kGroupName, solution.positions);
  const auto achieved = scene->forwardKinematics(q_solution, kTipFrame, kBaseFrame);
  EXPECT_TRUE(achieved.isApprox(goal.tform, 1e-2));
}

TEST_F(RoboPlanSimpleIkTest, InvalidGroupName) {
  // An unknown joint group must fail to even construct the solver.
  SimpleIkOptions options;
  options.group_name = "not_a_group";
  EXPECT_THROW(SimpleIk(scene, options), std::runtime_error);
}

TEST_F(RoboPlanSimpleIkTest, InvalidTipFrame) {
  // An unknown tip frame must fail when solving.
  SimpleIkOptions options;
  options.group_name = kGroupName;
  auto ik = std::make_unique<SimpleIk>(scene, options);

  CartesianConfiguration goal;
  goal.base_frame = kBaseFrame;
  goal.tip_frame = "not_a_frame";

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration solution;
  EXPECT_THROW(ik->solveIk(goal, start, solution), std::runtime_error);
}

TEST_F(RoboPlanSimpleIkTest, CollisionChecking) {
  // The same reachable target succeeds when collisions are ignored, but fails
  // once an obstacle makes every candidate configuration collide.

  const auto goal = reachableGoal();
  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration solution;

  // Without collision checking, the solver reaches the target.
  SimpleIkOptions options;
  options.group_name = kGroupName;
  options.check_collisions = false;
  options.max_restarts = 0;
  options.max_time = kMaxSolveTime;
  auto ik = std::make_unique<SimpleIk>(scene, options);
  ASSERT_TRUE(ik->solveIk(goal, start, solution));

  // Wrap the whole robot in a box so any configuration is in collision.
  ASSERT_TRUE(scene
                  ->addBoxGeometry("wall", "universe", Box(4.0, 4.0, 4.0),
                                   Eigen::Matrix4d::Identity(), Eigen::Vector4d(0.5, 0.5, 0.5, 0.5))
                  .has_value());

  options.check_collisions = true;
  ik = std::make_unique<SimpleIk>(scene, options);
  EXPECT_FALSE(ik->solveIk(goal, start, solution));
}

TEST_F(RoboPlanSimpleIkTest, RestartsOnlyRandomizeGroupJoints) {
  // When the group is a subset of the model, random restarts must keep the joints outside the
  // group at their current values, since the solver cannot move them.

  // Plan with every arm joint except the shoulder pan, which is held away from zero.
  const std::string sub_group_name = "arm_without_pan";
  ASSERT_TRUE(scene->addGroupFromChain(sub_group_name, "shoulder_link", "tool0").has_value());
  const Eigen::VectorXd q_arm{{1.0, -1.0, 1.0, -1.5, -1.5, 0.0}};
  const auto q_goal = scene->toFullJointPositions(kGroupName, q_arm);
  scene->setJointPositions(q_goal);

  // The goal is reachable by the 5-DOF group only with the pan joint at its current value.
  CartesianConfiguration goal;
  goal.base_frame = kBaseFrame;
  goal.tip_frame = kTipFrame;
  goal.tform = scene->forwardKinematics(q_goal, kTipFrame, kBaseFrame);

  // Block the elbow of the seed's IK branch so the first attempt fails and a restart is needed.
  Eigen::Matrix4d obstacle_tform = Eigen::Matrix4d::Identity();
  obstacle_tform.block<3, 1>(0, 3) =
      scene->forwardKinematics(q_goal, "forearm_link").block<3, 1>(0, 3);
  ASSERT_TRUE(scene
                  ->addSphereGeometry("elbow_obstacle", "universe", Sphere(0.1), obstacle_tform,
                                      Eigen::Vector4d(0.5, 0.5, 0.5, 0.5))
                  .has_value());
  ASSERT_TRUE(scene->hasCollisions(q_goal));

  SimpleIkOptions options;
  options.group_name = sub_group_name;
  options.max_time = kMaxSolveTime;
  options.max_restarts = 50;
  auto ik = std::make_unique<SimpleIk>(scene, options);
  ik->setRngSeed(286);

  JointConfiguration start;
  start.positions = q_arm.tail(5);
  JointConfiguration solution;
  ASSERT_TRUE(ik->solveIk(goal, start, solution));

  // The solution must reach the goal and be collision free with the pan joint left untouched.
  const auto q_solution = scene->toFullJointPositions(sub_group_name, solution.positions);
  EXPECT_DOUBLE_EQ(q_solution[0], q_goal[0]);
  const auto achieved = scene->forwardKinematics(q_solution, kTipFrame, kBaseFrame);
  EXPECT_TRUE(achieved.isApprox(goal.tform, 1e-2));
  EXPECT_FALSE(scene->hasCollisions(q_solution));
}

TEST_F(RoboPlanSimpleIkTest, SolveIkFromFullConfiguration) {
  // The joints outside the group must come from q_start, not from the scene's current state,
  // which the solve must leave unchanged.

  // Plan with every arm joint except the shoulder pan, held at 1.0 in q_start but at zero in the
  // scene.
  const std::string sub_group_name = "arm_without_pan";
  ASSERT_TRUE(scene->addGroupFromChain(sub_group_name, "shoulder_link", "tool0").has_value());
  const Eigen::VectorXd q_arm{{1.0, -1.0, 1.0, -1.5, -1.5, 0.0}};
  const auto q_goal = scene->toFullJointPositions(kGroupName, q_arm);
  const Eigen::VectorXd q_scene = scene->getCurrentJointPositions();
  ASSERT_NE(q_scene[0], q_goal[0]);

  // The goal is reachable by the 5-DOF group only with the pan joint at 1.0.
  CartesianConfiguration goal;
  goal.base_frame = kBaseFrame;
  goal.tip_frame = kTipFrame;
  goal.tform = scene->forwardKinematics(q_goal, kTipFrame, kBaseFrame);

  SimpleIkOptions options;
  options.group_name = sub_group_name;
  options.max_time = kMaxSolveTime;
  auto ik = std::make_unique<SimpleIk>(scene, options);
  ik->setRngSeed(286);

  // Start from the pan at 1.0 and the rest of the arm at zero.
  Eigen::VectorXd q_start = q_scene;
  q_start[0] = q_goal[0];
  Eigen::VectorXd q_solution;
  ASSERT_TRUE(ik->solveIk(goal, q_start, q_solution));
  ASSERT_EQ(q_solution.size(), q_start.size());

  // The pan joint left at q_start, the goal reached, and the scene untouched.
  EXPECT_DOUBLE_EQ(q_solution[0], q_start[0]);
  const auto achieved = scene->forwardKinematics(q_solution, kTipFrame, kBaseFrame);
  EXPECT_TRUE(achieved.isApprox(goal.tform, 1e-2));
  EXPECT_TRUE(scene->getCurrentJointPositions().isApprox(q_scene));
}

TEST_F(RoboPlanSimpleIkTest, SolveIkFromFullConfigurationFailures) {
  SimpleIkOptions options;
  options.group_name = kGroupName;
  options.max_time = kMaxSolveTime;
  auto ik = std::make_unique<SimpleIk>(scene, options);
  const Eigen::VectorXd q_start = scene->getCurrentJointPositions();
  Eigen::VectorXd q_solution;

  // A configuration of the wrong size, and an unknown tip frame, throw like the other overloads.
  EXPECT_THROW(ik->solveIk(reachableGoal(), Eigen::VectorXd::Zero(1), q_solution),
               std::runtime_error);
  CartesianConfiguration unknown_tip;
  unknown_tip.base_frame = kBaseFrame;
  unknown_tip.tip_frame = "not_a_frame";
  EXPECT_THROW(ik->solveIk(unknown_tip, q_start, q_solution), std::runtime_error);

  // An unreachable goal: no solution.
  auto far = reachableGoal();
  far.tform(0, 3) += 10.0;
  options.max_time = 0.05;
  ik = std::make_unique<SimpleIk>(scene, options);
  EXPECT_FALSE(ik->solveIk(std::vector<CartesianConfiguration>{far}, q_start, q_solution));
}

}  // namespace roboplan
