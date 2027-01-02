#include <gtest/gtest.h>
#include <stdexcept>

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <roboplan/core/scene.hpp>
#include <roboplan_cartesian_planning/cartesian_path_planner.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_oink/constraints/position_limit.hpp>
#include <roboplan_oink/constraints/velocity_limit.hpp>
#include <roboplan_oink/optimal_ik.hpp>
#include <roboplan_oink/tasks/configuration.hpp>
#include <roboplan_oink/tasks/frame.hpp>

namespace roboplan {

namespace {
constexpr char kGroup[] = "arm";
constexpr char kBaseFrame[] = "base";
constexpr char kTipFrame[] = "tool0";
}  // namespace

class CartesianPlannerTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const auto urdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.urdf";
    const auto srdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.srdf";
    // Load the YAML config so the joint acceleration limits are populated (they back the
    // peak-acceleration-ratio checks and the TOPP-RA re-timing).
    const auto yaml_config_path = model_prefix / "ur_robot_model" / "ur5_config.yaml";
    const std::vector<std::filesystem::path> package_paths = {
        example_models::get_package_share_dir()};
    const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
    scene_ = std::make_shared<Scene>("test_scene", description);
    scene_->importJointLimitsFromConfig(loadJointLimitsConfig(yaml_config_path));
    if (const auto imported = scene_->importSrdf(loadTextFile(srdf_path)); !imported) {
      throw std::runtime_error(imported.error());
    }
  }

  /// @brief Builds a single-frame straight-line CartesianPath of `num_waypoints` points
  /// starting at the current tool pose and translating by `delta` (meters) per step
  /// along the world X axis of the base frame.
  CartesianPath makeLinePath(const Eigen::VectorXd& q_start_full, int num_waypoints, double delta) {
    const Eigen::Matrix4d start = scene_->forwardKinematics(q_start_full, kTipFrame, kBaseFrame);
    std::vector<Eigen::Matrix4d> waypoints;
    for (int i = 0; i < num_waypoints; ++i) {
      Eigen::Matrix4d pose = start;
      pose(0, 3) += i * delta;
      waypoints.push_back(pose);
    }
    return CartesianPath({kBaseFrame}, {kTipFrame}, {waypoints});
  }

  /// @brief Builds a corner-heavy zigzag CartesianPath (a small boustrophedon sweep in the
  /// base-frame y-z plane) starting at the current tool pose: `num_passes` passes of
  /// `pass_length` meters along y, stepping `pass_length / (num_passes - 1)` along z between
  /// passes, with sharp 90-degree corners.
  CartesianPath makeZigzagPath(const Eigen::VectorXd& q_start_full, int num_passes,
                               double pass_length) {
    const Eigen::Matrix4d start = scene_->forwardKinematics(q_start_full, kTipFrame, kBaseFrame);
    std::vector<Eigen::Matrix4d> waypoints;
    for (int i = 0; i < num_passes; ++i) {
      const double z = num_passes > 1 ? pass_length * i / (num_passes - 1) : 0.0;
      // Alternate the sweep direction each pass to zigzag instead of retracing.
      const double y_start = (i % 2 == 0) ? 0.0 : pass_length;
      for (const double y : {y_start, pass_length - y_start}) {
        Eigen::Matrix4d pose = start;
        pose(1, 3) += y;
        pose(2, 3) += z;
        waypoints.push_back(pose);
      }
    }
    return CartesianPath({kBaseFrame}, {kTipFrame}, {waypoints});
  }

public:
  std::shared_ptr<Scene> scene_;
};

TEST_F(CartesianPlannerTest, TracesStraightLineWithinTolerance) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  options.max_linear_speed = 0.05;
  options.position_tolerance = 0.005;
  options.orientation_tolerance = 0.01;

  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();

  // A short, clearly reachable line (5 cm total) from the current pose.
  const CartesianPath path = makeLinePath(q_start.positions, 3, 0.025);

  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  const JointTrajectory& traj = *result;
  ASSERT_GE(traj.positions.size(), 2u);
  EXPECT_EQ(traj.times.size(), traj.positions.size());
  EXPECT_EQ(traj.velocities.size(), traj.positions.size());
  EXPECT_EQ(traj.accelerations.size(), traj.positions.size());

  // Times must be strictly increasing.
  for (size_t i = 1; i < traj.times.size(); ++i) {
    EXPECT_GT(traj.times.at(i), traj.times.at(i - 1));
  }

  // The final configuration must reach the final waypoint within tolerance.
  const Eigen::VectorXd q_full_final = scene_->toFullJointPositions(kGroup, traj.positions.back());
  const Eigen::Matrix4d fk_final = scene_->forwardKinematics(q_full_final, kTipFrame, kBaseFrame);
  const Eigen::Matrix4d& goal = path.tforms.at(0).back();
  const double final_position_error = (fk_final.block<3, 1>(0, 3) - goal.block<3, 1>(0, 3)).norm();
  EXPECT_LE(final_position_error, options.position_tolerance + 1e-6);

  // The achieved path length should be close to the commanded 5 cm line.
  EXPECT_NEAR(planner.computeAchievedPathLength(traj, path), 0.05, 0.01);
}

TEST_F(CartesianPlannerTest, RespectsJointVelocityAndPositionLimits) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  // Command an aggressive speed so the velocity limits are actively binding.
  options.max_linear_speed = 0.5;
  options.position_tolerance = 0.01;
  options.orientation_tolerance = 0.05;

  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  const CartesianPath path = makeLinePath(q_start.positions, 4, 0.05);

  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  const JointTrajectory& traj = *result;
  const auto velocity_limits = scene_->getVelocityLimitVectors(kGroup);
  ASSERT_TRUE(velocity_limits.has_value());
  const Eigen::VectorXd v_max = velocity_limits->second.cwiseAbs();

  // Allow a small relative slack for the QP's constraint-satisfaction tolerance.
  const Eigen::ArrayXd velocity_bound = v_max.array() * 1.01 + 1e-6;
  for (const auto& velocity : traj.velocities) {
    ASSERT_EQ(velocity.size(), v_max.size());
    EXPECT_TRUE((velocity.array().abs() <= velocity_bound).all())
        << "peak |q_dot| = " << velocity.array().abs().maxCoeff() << " exceeds limit "
        << v_max.maxCoeff();
  }

  // Every configuration along the trajectory must respect joint position limits.
  for (const auto& group_positions : traj.positions) {
    const Eigen::VectorXd q_full = scene_->toFullJointPositions(kGroup, group_positions);
    EXPECT_TRUE(scene_->isValidConfiguration(q_full));
  }
}

TEST_F(CartesianPlannerTest, TracesMultiFramePathDefault) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  options.max_linear_speed = 0.05;
  options.position_tolerance = 0.005;
  options.orientation_tolerance = 0.01;
  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();

  // A coordinated two-end-effector path: trace the same tip frame against two identical,
  // trivially consistent references. This exercises the multi-frame plumbing while staying
  // kinematically feasible for a single arm.
  CartesianPath path = makeLinePath(q_start.positions, 3, 0.025);
  path.base_frames.push_back(kBaseFrame);
  path.tip_frames.push_back(kTipFrame);
  path.tforms.push_back(path.tforms.at(0));

  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  // The final configuration must reach the final waypoint within tolerance.
  const Eigen::VectorXd q_full_final =
      scene_->toFullJointPositions(kGroup, result->positions.back());
  const Eigen::Matrix4d fk_final = scene_->forwardKinematics(q_full_final, kTipFrame, kBaseFrame);
  const Eigen::Matrix4d& goal = path.tforms.at(0).back();
  const double final_position_error = (fk_final.block<3, 1>(0, 3) - goal.block<3, 1>(0, 3)).norm();
  EXPECT_LE(final_position_error, options.position_tolerance + 1e-6);
}

TEST_F(CartesianPlannerTest, RejectsMismatchedFramePath) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();

  // Add a base/tip frame without a matching transform list: an inconsistent path.
  CartesianPath path = makeLinePath(q_start.positions, 2, 0.02);
  path.base_frames.push_back(kBaseFrame);
  path.tip_frames.push_back(kTipFrame);

  const auto result = planner.plan(path, q_start);
  ASSERT_FALSE(result.has_value());
}

TEST_F(CartesianPlannerTest, CustomComponentsTracesLine) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  options.max_linear_speed = 0.05;
  options.position_tolerance = 0.005;
  options.orientation_tolerance = 0.01;

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  const CartesianPath path = makeLinePath(q_start.positions, 3, 0.025);

  // Build a caller-owned Oink setup mirroring the planner's built-in default.
  auto oink = std::make_shared<Oink>(*scene_, kGroup);

  CartesianConfiguration target;
  target.base_frame = "";  // Target is interpreted in the world frame.
  target.tip_frame = kTipFrame;
  target.tform = scene_->forwardKinematics(q_start.positions, kTipFrame);
  FrameTaskOptions frame_options;
  frame_options.priority = 1;
  auto frame_task = std::make_shared<FrameTask>(*oink, *scene_, target, frame_options);

  const Eigen::VectorXd joint_weights = Eigen::VectorXd::Constant(oink->num_variables, 0.05);
  ConfigurationTaskOptions config_options;
  config_options.priority = 2;
  const Eigen::VectorXd target_q = q_start.positions(oink->q_indices);
  auto config_task =
      std::make_shared<ConfigurationTask>(*oink, target_q, joint_weights, config_options);

  const auto velocity_limits = scene_->getVelocityLimitVectors(kGroup);
  ASSERT_TRUE(velocity_limits.has_value());
  const Eigen::VectorXd v_max = velocity_limits->second.cwiseAbs();

  CartesianPlannerComponents components;
  components.oink = oink;
  components.tracking_tasks = {frame_task};
  components.extra_tasks = {config_task};
  components.constraints = {std::make_shared<VelocityLimit>(*oink, options.dt, v_max),
                            std::make_shared<PositionLimit>(*oink, 1.0)};

  CartesianPathPlanner planner(scene_, options, components);
  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  const Eigen::VectorXd q_full_final =
      scene_->toFullJointPositions(kGroup, result->positions.back());
  const Eigen::Matrix4d fk_final = scene_->forwardKinematics(q_full_final, kTipFrame, kBaseFrame);
  const Eigen::Matrix4d& goal = path.tforms.at(0).back();
  const double final_position_error = (fk_final.block<3, 1>(0, 3) - goal.block<3, 1>(0, 3)).norm();
  EXPECT_LE(final_position_error, options.position_tolerance + 1e-6);
}

TEST_F(CartesianPlannerTest, CustomComponentsConstructorValidatesInputs) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;

  // Null Oink is rejected.
  CartesianPlannerComponents components;
  EXPECT_THROW(CartesianPathPlanner(scene_, options, components), std::runtime_error);

  // Empty tracking tasks are rejected.
  components.oink = std::make_shared<Oink>(*scene_, kGroup);
  EXPECT_THROW(CartesianPathPlanner(scene_, options, components), std::runtime_error);

  // A null tracking-task entry is rejected.
  components.tracking_tasks = {nullptr};
  EXPECT_THROW(CartesianPathPlanner(scene_, options, components), std::runtime_error);
}

TEST_F(CartesianPlannerTest, CustomComponentsRejectsFrameCountMismatch) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();

  auto oink = std::make_shared<Oink>(*scene_, kGroup);
  CartesianConfiguration target;
  target.base_frame = "";
  target.tip_frame = kTipFrame;
  target.tform = scene_->forwardKinematics(q_start.positions, kTipFrame);
  FrameTaskOptions frame_options;
  frame_options.priority = 1;
  auto frame_task = std::make_shared<FrameTask>(*oink, *scene_, target, frame_options);

  CartesianPlannerComponents components;
  components.oink = oink;
  components.tracking_tasks = {frame_task};  // one tracking task

  CartesianPathPlanner planner(scene_, options, components);

  // A two-end-effector path with only one tracking task must be rejected.
  CartesianPath path = makeLinePath(q_start.positions, 2, 0.02);
  path.base_frames.push_back(kBaseFrame);
  path.tip_frames.push_back(kTipFrame);
  path.tforms.push_back(path.tforms.at(0));

  const auto result = planner.plan(path, q_start);
  ASSERT_FALSE(result.has_value());
}

TEST_F(CartesianPlannerTest, TimeOptimalModeRespectsVelocityAndAccelerationLimits) {
  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  const CartesianPath path = makeLinePath(q_start.positions, 4, 0.05);

  CartesianPlannerOptions time_optimal_options;
  time_optimal_options.group_name = kGroup;
  time_optimal_options.position_tolerance = 0.01;
  time_optimal_options.orientation_tolerance = 0.05;
  time_optimal_options.speed_mode = CartesianSpeedMode::TimeOptimal;
  CartesianPathPlanner planner(scene_, time_optimal_options);
  const auto time_optimal_result = planner.plan(path, q_start);
  ASSERT_TRUE(time_optimal_result.has_value()) << time_optimal_result.error();

  // Allow a small slack for spline/discretization and the QP tolerance.
  const auto [peak_velocity_ratio, peak_acceleration_ratio] =
      planner.computePeakLimitRatios(*time_optimal_result);
  EXPECT_LE(peak_velocity_ratio, 1.1);
  EXPECT_LE(peak_acceleration_ratio, 1.1);
  EXPECT_GE(time_optimal_result->positions.size(), 2u);
}

// TimeOptimal must actually be time-optimal: on a corner-heavy path it should beat the
// conservative Bounded mode by a wide margin.
TEST_F(CartesianPlannerTest, TimeOptimalIsFasterThanBoundedOnCornerHeavyPath) {
  // Non-singular UR5 ready pose: tracking a zigzag from the default all-zeros (outstretched)
  // configuration fights the elbow singularity and makes both planners pathologically slow.
  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  q_start.positions.head(6) << 0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0;
  scene_->setJointPositions(q_start.positions);
  const CartesianPath path = makeZigzagPath(q_start.positions, 3, 0.08);

  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  options.position_tolerance = 0.01;
  options.orientation_tolerance = 0.05;

  options.speed_mode = CartesianSpeedMode::TimeOptimal;
  CartesianPathPlanner time_optimal_planner(scene_, options);
  const auto time_optimal_result = time_optimal_planner.plan(path, q_start);
  ASSERT_TRUE(time_optimal_result.has_value()) << time_optimal_result.error();

  options.speed_mode = CartesianSpeedMode::Bounded;
  CartesianPathPlanner bounded_planner(scene_, options);
  const auto bounded_result = bounded_planner.plan(path, q_start);
  ASSERT_TRUE(bounded_result.has_value()) << bounded_result.error();

  ASSERT_FALSE(time_optimal_result->times.empty());
  ASSERT_FALSE(bounded_result->times.empty());
  const double time_optimal_duration = time_optimal_result->times.back();
  const double bounded_duration = bounded_result->times.back();
  EXPECT_LT(time_optimal_duration, bounded_duration)
      << "TimeOptimal (" << time_optimal_duration << " s) should beat Bounded (" << bounded_duration
      << " s) on a corner-heavy path; a crawling TimeOptimal result "
      << "indicates the TOPP-RA input trace is poorly conditioned (e.g. jitter at dense "
      << "waypoint spacing).";

  // The re-timing must still respect the joint limits.
  const auto [peak_velocity_ratio, peak_acceleration_ratio] =
      time_optimal_planner.computePeakLimitRatios(*time_optimal_result);
  EXPECT_LE(peak_velocity_ratio, 1.1);
  EXPECT_LE(peak_acceleration_ratio, 1.2);
}

TEST_F(CartesianPlannerTest, BoundedModeBoundsAccelerationAndStartsStopsAtRest) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.dt = 0.01;
  // Aggressive commanded speed so the acceleration bounds are active.
  options.max_linear_speed = 0.5;
  options.max_linear_acceleration = 0.5;
  options.max_angular_acceleration = 2.5;
  options.position_tolerance = 0.01;
  options.orientation_tolerance = 0.05;
  options.speed_mode = CartesianSpeedMode::Bounded;

  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  const CartesianPath path = makeLinePath(q_start.positions, 4, 0.05);

  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  const JointTrajectory& traj = *result;
  ASSERT_GE(traj.velocities.size(), 3u);

  // The trajectory starts and stops at rest, so the first and last joint velocities should be
  // (near) zero.
  EXPECT_LT(traj.velocities.front().cwiseAbs().maxCoeff(), 1e-6);
  EXPECT_LT(traj.velocities.back().cwiseAbs().maxCoeff(), 0.05);

  // The trajectory must still respect the joint limits.
  const auto [peak_velocity_ratio, peak_acceleration_ratio] = planner.computePeakLimitRatios(traj);
  EXPECT_LE(peak_acceleration_ratio, 1.1);
  EXPECT_LE(peak_velocity_ratio, 1.1);
}

// Bounded mode speeds the tool up and slows it down monotonically along a straight run, holding the
// commanded speed in between, and stops at the path's sharp corners.
TEST_F(CartesianPlannerTest, BoundedModeHasTrapezoidalToolSpeed) {
  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  q_start.positions.head(6) << 0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0;
  scene_->setJointPositions(q_start.positions);

  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.speed_mode = CartesianSpeedMode::Bounded;
  CartesianPathPlanner planner(scene_, options);

  const auto tool_speeds = [&](const JointTrajectory& traj) {
    std::vector<double> speeds;
    Eigen::Vector3d previous = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < traj.positions.size(); ++i) {
      const Eigen::VectorXd q_full = scene_->toFullJointPositions(kGroup, traj.positions.at(i));
      const Eigen::Vector3d position =
          scene_->forwardKinematics(q_full, kTipFrame, kBaseFrame).block<3, 1>(0, 3);
      if (i > 0) {
        speeds.push_back((position - previous).norm() / options.dt);
      }
      previous = position;
    }
    return speeds;
  };

  // Collinear waypoints form a single run.
  const auto line = planner.plan(makeLinePath(q_start.positions, 4, 0.05), q_start);
  ASSERT_TRUE(line.has_value()) << line.error();
  const std::vector<double> speeds = tool_speeds(*line);
  const auto peak = std::max_element(speeds.begin(), speeds.end());
  EXPECT_NEAR(*peak, options.max_linear_speed, 0.002);
  for (auto it = speeds.begin(); it + 1 < speeds.end(); ++it) {
    if (it < peak) {
      EXPECT_LE(*it, *(it + 1) + 1e-4);
    } else {
      EXPECT_GE(*it, *(it + 1) - 1e-4);
    }
  }

  // The zigzag's tool speed drops to rest at each of its 4 interior corners.
  const auto zigzag = planner.plan(makeZigzagPath(q_start.positions, 3, 0.08), q_start);
  ASSERT_TRUE(zigzag.has_value()) << zigzag.error();
  const std::vector<double> zigzag_speeds = tool_speeds(*zigzag);
  int stops = 0;
  for (size_t i = 1; i + 1 < zigzag_speeds.size(); ++i) {
    stops += zigzag_speeds.at(i) < 0.01 && zigzag_speeds.at(i) <= zigzag_speeds.at(i - 1) &&
             zigzag_speeds.at(i) < zigzag_speeds.at(i + 1);
  }
  EXPECT_EQ(stops, 4);

  // With a corner tolerance above the zigzag's 90 degree turns, it flows through them instead.
  options.corner_tolerance = 2.0;
  const auto flowing = CartesianPathPlanner(scene_, options)
                           .plan(makeZigzagPath(q_start.positions, 3, 0.08), q_start);
  ASSERT_TRUE(flowing.has_value()) << flowing.error();
  const std::vector<double> flowing_speeds = tool_speeds(*flowing);
  EXPECT_GT(*std::min_element(flowing_speeds.begin() + 10, flowing_speeds.end() - 10), 0.01);
}

// Where a joint limit binds partway along a run, Bounded mode slows the tool down only there,
// reaching the commanded speed elsewhere, and keeps every joint within its limits.
TEST_F(CartesianPlannerTest, BoundedModeSlowsOnlyWhereJointLimitsBind) {
  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  q_start.positions.head(6) << 0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0;
  scene_->setJointPositions(q_start.positions);

  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.speed_mode = CartesianSpeedMode::Bounded;
  options.velocity_scale = 0.1;
  options.acceleration_scale = 0.1;
  CartesianPathPlanner planner(scene_, options);

  // Stretching the arm out makes the elbow move faster and faster for the same tool speed.
  const auto result = planner.plan(makeLinePath(q_start.positions, 2, -0.3), q_start);
  ASSERT_TRUE(result.has_value()) << result.error();
  std::vector<double> speeds;
  Eigen::Vector3d previous = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < result->positions.size(); ++i) {
    const Eigen::VectorXd q_full = scene_->toFullJointPositions(kGroup, result->positions.at(i));
    const Eigen::Vector3d position =
        scene_->forwardKinematics(q_full, kTipFrame, kBaseFrame).block<3, 1>(0, 3);
    if (i > 0) {
      speeds.push_back((position - previous).norm() / options.dt);
    }
    previous = position;
  }
  EXPECT_NEAR(*std::max_element(speeds.begin(), speeds.end()), options.max_linear_speed, 0.002);
  const size_t fifth = speeds.size() / 5;
  EXPECT_LT(*std::min_element(speeds.begin() + fifth, speeds.end() - fifth),
            0.5 * options.max_linear_speed);

  // The ratios are against the unscaled limits.
  const auto [peak_velocity_ratio, peak_acceleration_ratio] =
      planner.computePeakLimitRatios(*result);
  EXPECT_LE(peak_velocity_ratio, options.velocity_scale + 1e-3);
  EXPECT_LE(peak_acceleration_ratio, options.acceleration_scale + 1e-3);
}

TEST_F(CartesianPlannerTest, PeakLimitRatiosSkipUnlimitedJoints) {
  // Without the YAML config the URDF provides no acceleration limits.
  const auto model_prefix = example_models::get_package_models_dir();
  auto scene = std::make_shared<Scene>(
      "no_accel_limits",
      loadUrdfSceneDescription(model_prefix / "ur_robot_model" / "ur5_gripper.urdf",
                               {example_models::get_package_share_dir()}));
  ASSERT_TRUE(
      scene->importSrdf(loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.srdf")));
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  CartesianPathPlanner planner(scene, options);

  JointTrajectory traj;
  traj.velocities = {Eigen::VectorXd::Constant(6, 0.1)};
  traj.accelerations = {Eigen::VectorXd::Constant(6, 1.0)};
  const auto [peak_velocity_ratio, peak_acceleration_ratio] = planner.computePeakLimitRatios(traj);
  EXPECT_GT(peak_velocity_ratio, 0.0);
  EXPECT_EQ(peak_acceleration_ratio, 0.0);
}

TEST_F(CartesianPlannerTest, RejectsBadSeedSize) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = Eigen::VectorXd::Zero(3);  // wrong size
  const CartesianPath path = makeLinePath(scene_->getCurrentJointPositions(), 2, 0.02);

  const auto result = planner.plan(path, q_start);
  ASSERT_FALSE(result.has_value());
}

TEST_F(CartesianPlannerTest, ValidateRejectsInvalidOptions) {
  EXPECT_TRUE(CartesianPlannerOptions{}.validate().has_value());

  const auto expect_invalid = [](const CartesianPlannerOptions& options,
                                 const std::string& message) {
    const auto result = options.validate();
    ASSERT_FALSE(result.has_value()) << message;
    EXPECT_EQ(result.error(), message);
  };
  for (const double bad : {0.0, -0.01}) {
    CartesianPlannerOptions options;
    options.dt = bad;
    expect_invalid(options, "dt must be strictly positive.");
    options = {};
    options.position_tolerance = bad;
    expect_invalid(options,
                   "position_tolerance and orientation_tolerance must be strictly positive.");
    options = {};
    options.orientation_tolerance = bad;
    expect_invalid(options,
                   "position_tolerance and orientation_tolerance must be strictly positive.");
  }
  for (const double bad : {0.0, -0.1, 1.1}) {
    CartesianPlannerOptions options;
    options.velocity_scale = bad;
    expect_invalid(options, "velocity_scale must be in the interval (0, 1].");
    options = {};
    options.acceleration_scale = bad;
    expect_invalid(options, "acceleration_scale must be in the interval (0, 1].");
  }
  CartesianPlannerOptions options;
  options.corner_tolerance = -0.01;
  expect_invalid(options, "corner_tolerance must be non-negative.");
  options.corner_tolerance = 0.0;
  EXPECT_TRUE(options.validate().has_value());
}

TEST_F(CartesianPlannerTest, PlanRejectsInvalidOptions) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  options.velocity_scale = 1.5;
  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  const CartesianPath path = makeLinePath(q_start.positions, 2, 0.02);

  const auto result = planner.plan(path, q_start);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), "velocity_scale must be in the interval (0, 1].");
}

TEST_F(CartesianPlannerTest, RejectsPathInCollisionInBothSpeedModes) {
  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();
  ASSERT_FALSE(scene_->hasCollisions(q_start.positions));

  // A box around the end of a 15 cm line, clear of the start.
  const CartesianPath path = makeLinePath(q_start.positions, 7, 0.025);
  const Eigen::Matrix4d box_tform =
      scene_->forwardKinematics(q_start.positions, kBaseFrame) * path.tforms.at(0).back();
  ASSERT_TRUE(scene_->addBoxGeometry("box", "universe", Box(0.05, 0.05, 0.05), box_tform,
                                     Eigen::Vector4d(1.0, 0.0, 0.0, 1.0)));
  ASSERT_FALSE(scene_->hasCollisions(q_start.positions));

  for (const auto mode : {CartesianSpeedMode::Bounded, CartesianSpeedMode::TimeOptimal}) {
    CartesianPlannerOptions options;
    options.group_name = kGroup;
    options.speed_mode = mode;
    CartesianPathPlanner planner(scene_, options);

    const auto result = planner.plan(path, q_start);
    ASSERT_FALSE(result.has_value());
    EXPECT_NE(result.error().find("in collision"), std::string::npos) << result.error();
    EXPECT_NE(result.error().find("box"), std::string::npos) << result.error();
  }
}

TEST_F(CartesianPlannerTest, EmptyBaseFrame) {
  CartesianPlannerOptions options;
  options.group_name = kGroup;
  CartesianPathPlanner planner(scene_, options);

  JointConfiguration q_start;
  q_start.positions = scene_->getCurrentJointPositions();

  const Eigen::Matrix4d start = scene_->forwardKinematics(q_start.positions, kTipFrame);
  std::vector<Eigen::Matrix4d> waypoints;
  for (int i = 0; i < 3; ++i) {
    Eigen::Matrix4d pose = start;
    pose(0, 3) += i * 0.025;
    waypoints.push_back(pose);
  }
  const CartesianPath path({""}, {kTipFrame}, {waypoints});  // Empty base frame means world

  const auto result = planner.plan(path, q_start);
  ASSERT_TRUE(result.has_value()) << result.error();

  const Eigen::VectorXd q_full_final =
      scene_->toFullJointPositions(kGroup, result->positions.back());
  const Eigen::Matrix4d fk_final = scene_->forwardKinematics(q_full_final, kTipFrame);
  EXPECT_LE((fk_final.block<3, 1>(0, 3) - waypoints.back().block<3, 1>(0, 3)).norm(),
            options.position_tolerance + 1e-6);
}

}  // namespace roboplan
