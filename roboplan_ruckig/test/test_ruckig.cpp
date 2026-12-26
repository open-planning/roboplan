#include <algorithm>
#include <cmath>
#include <filesystem>
#include <gtest/gtest.h>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_utils.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_ruckig/ruckig.hpp>

namespace roboplan {

namespace {

constexpr double kTol = 1e-4;
constexpr double kJerkTol = 0.2;

std::shared_ptr<Scene> loadUr5Scene(bool load_limits = true) {
  const auto share_dir = example_models::get_package_share_dir();
  const auto model_dir = share_dir / "roboplan_example_models" / "models" / "ur_robot_model";
  const auto description = loadUrdfSceneDescription(model_dir / "ur5_gripper.urdf", {share_dir});
  auto scene = std::make_shared<Scene>("ur5_test_scene", description);
  if (load_limits) {
    scene->importJointLimitsFromConfig(loadJointLimitsConfig(model_dir / "ur5_config.yaml"));
  }
  const auto imported = scene->importSrdf(loadTextFile(model_dir / "ur5_gripper.srdf"));
  EXPECT_TRUE(imported.has_value());
  return scene;
}

std::shared_ptr<Scene> loadKinovaScene() {
  const auto share_dir = example_models::get_package_share_dir();
  const auto model_dir = share_dir / "roboplan_example_models" / "models" / "kinova_robot_model";
  const auto description = loadUrdfSceneDescription(model_dir / "kinova_robotiq.urdf", {share_dir});
  auto scene = std::make_shared<Scene>("kinova_test_scene", description);
  scene->importJointLimitsFromConfig(
      loadJointLimitsConfig(model_dir / "kinova_robotiq_config.yaml"));
  const auto imported = scene->importSrdf(loadTextFile(model_dir / "kinova_robotiq.srdf"));
  EXPECT_TRUE(imported.has_value());
  return scene;
}

std::shared_ptr<Scene> loadStretchScene() {
  const auto share_dir = example_models::get_package_share_dir();
  const auto model_dir = share_dir / "roboplan_example_models" / "models" / "stretch4_robot_model";
  const auto description = loadUrdfSceneDescription(model_dir / "stretch4_pg4.urdf", {share_dir});
  auto scene = std::make_shared<Scene>("stretch_test_scene", description);
  scene->importJointLimitsFromConfig(loadJointLimitsConfig(model_dir / "stretch4_pg4_config.yaml"));
  const auto imported = scene->importSrdf(loadTextFile(model_dir / "stretch4_pg4.srdf"));
  EXPECT_TRUE(imported.has_value());
  return scene;
}

void expectTrajectoryWithinLimits(const JointTrajectory& traj, const Eigen::VectorXd& v_max,
                                  const Eigen::VectorXd& a_max, const Eigen::VectorXd& j_max,
                                  double tol = kTol, double jerk_tol = kJerkTol) {
  ASSERT_GE(traj.times.size(), 1u);
  ASSERT_EQ(traj.positions.size(), traj.times.size());
  ASSERT_EQ(traj.velocities.size(), traj.times.size());
  ASSERT_EQ(traj.accelerations.size(), traj.times.size());

  for (size_t i = 0; i < traj.times.size(); ++i) {
    if (i > 0) {
      EXPECT_GT(traj.times[i], traj.times[i - 1]);
    }
    for (Eigen::Index d = 0; d < v_max.size(); ++d) {
      EXPECT_LE(std::abs(traj.velocities[i][d]), v_max[d] + tol)
          << "Velocity exceeded at i=" << i << ", d=" << d;
      EXPECT_LE(std::abs(traj.accelerations[i][d]), a_max[d] + tol)
          << "Acceleration exceeded at i=" << i << ", d=" << d;
      if (i > 0) {
        const double dt = traj.times[i] - traj.times[i - 1];
        if (dt > 1e-6) {
          const double jerk =
              std::abs(traj.accelerations[i][d] - traj.accelerations[i - 1][d]) / dt;
          EXPECT_LE(jerk, j_max[d] + jerk_tol) << "Jerk exceeded at i=" << i << ", d=" << d;
        }
      }
    }
  }
}

}  // namespace

TEST(RuckigTest, ConstructionValidation) {
  auto ur5 = loadUr5Scene();
  EXPECT_NO_THROW(TrajectoryGeneratorRuckig(ur5, "arm"));
  EXPECT_NO_THROW(TrajectoryGeneratorRuckig(ur5, ""));
  EXPECT_THROW(TrajectoryGeneratorRuckig(nullptr, "arm"), std::runtime_error);
  EXPECT_THROW(TrajectoryGeneratorRuckig(ur5, "nonexistent_group"), std::runtime_error);

  RuckigOptions bad_dt;
  bad_dt.dt = 0.0;
  EXPECT_THROW(TrajectoryGeneratorRuckig(ur5, "arm", bad_dt), std::runtime_error);

  RuckigOptions bad_scale;
  bad_scale.jerk_scale = 1.5;
  EXPECT_THROW(TrajectoryGeneratorRuckig(ur5, "arm", bad_scale), std::runtime_error);

  RuckigOptions bad_size;
  bad_size.max_jerk = Eigen::VectorXd::Ones(3);
  EXPECT_THROW(TrajectoryGeneratorRuckig(ur5, "arm", bad_size), std::runtime_error);

  auto stretch = loadStretchScene();
  EXPECT_THROW(TrajectoryGeneratorRuckig(stretch, ""), std::runtime_error);
}

TEST(RuckigTest, RestToRestPointToPointRespectsLimits) {
  auto scene = loadUr5Scene();
  RuckigOptions options;
  options.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "arm", options);

  JointConfiguration start;
  start.joint_names = gen.getJointNames();
  start.positions = Eigen::VectorXd::Zero(6);

  JointConfiguration target;
  target.joint_names = gen.getJointNames();
  target.positions = Eigen::VectorXd(6);
  target.positions << 0.8, -0.5, 0.7, -0.4, 0.6, -0.9;

  const auto maybe_traj = gen.generate(start, target);
  ASSERT_TRUE(maybe_traj.has_value()) << maybe_traj.error();
  const auto& traj = maybe_traj.value();

  EXPECT_EQ(traj.joint_names, gen.getJointNames());
  EXPECT_DOUBLE_EQ(traj.times.front(), 0.0);
  EXPECT_TRUE(traj.positions.front().isApprox(start.positions, kTol));
  EXPECT_TRUE(traj.positions.back().isApprox(target.positions, kTol));
  EXPECT_TRUE(traj.velocities.front().isZero(kTol));
  EXPECT_TRUE(traj.velocities.back().isZero(kTol));
  EXPECT_TRUE(traj.accelerations.front().isZero(kTol));
  EXPECT_TRUE(traj.accelerations.back().isZero(kTol));

  const auto v_max = scene->getVelocityLimitVectors("arm")->second;
  const auto a_max = scene->getAccelerationLimitVectors("arm")->second;
  const auto j_max = scene->getJerkLimitVectors("arm")->second;
  expectTrajectoryWithinLimits(traj, v_max, a_max, j_max);
}

TEST(RuckigTest, NonZeroBoundaryStates) {
  auto scene = loadUr5Scene();
  RuckigOptions options;
  options.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "arm", options);

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  start.velocities = Eigen::VectorXd::Constant(6, 0.3);
  start.accelerations = Eigen::VectorXd::Constant(6, -0.2);

  JointConfiguration target;
  target.positions = Eigen::VectorXd::Constant(6, 0.5);
  target.velocities = Eigen::VectorXd::Constant(6, 0.1);
  target.accelerations = Eigen::VectorXd::Zero(6);

  const auto maybe_traj = gen.generate(start, target);
  ASSERT_TRUE(maybe_traj.has_value()) << maybe_traj.error();
  const auto& traj = maybe_traj.value();

  EXPECT_TRUE(traj.positions.front().isApprox(start.positions, kTol));
  EXPECT_TRUE(traj.velocities.front().isApprox(start.velocities, kTol));
  EXPECT_TRUE(traj.accelerations.front().isApprox(start.accelerations, kTol));
  EXPECT_TRUE(traj.positions.back().isApprox(target.positions, kTol));
  EXPECT_TRUE(traj.velocities.back().isApprox(target.velocities, kTol));
  EXPECT_TRUE(traj.accelerations.back().isZero(kTol));

  const auto v_max = scene->getVelocityLimitVectors("arm")->second;
  const auto a_max = scene->getAccelerationLimitVectors("arm")->second;
  const auto j_max = scene->getJerkLimitVectors("arm")->second;
  expectTrajectoryWithinLimits(traj, v_max, a_max, j_max);
}

TEST(RuckigTest, LimitScalingAndMinimumDuration) {
  auto scene = loadUr5Scene();
  TrajectoryGeneratorRuckig gen(scene, "arm");

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration target;
  target.positions = Eigen::VectorXd::Constant(6, 1.0);

  RuckigOptions fast_opts;
  fast_opts.dt = 0.01;
  const auto fast_traj = gen.generate(start, target, fast_opts);
  ASSERT_TRUE(fast_traj.has_value()) << fast_traj.error();

  RuckigOptions slow_opts;
  slow_opts.dt = 0.01;
  slow_opts.velocity_scale = 0.5;
  slow_opts.acceleration_scale = 0.5;
  slow_opts.jerk_scale = 0.5;
  const auto slow_traj = gen.generate(start, target, slow_opts);
  ASSERT_TRUE(slow_traj.has_value()) << slow_traj.error();
  EXPECT_GT(slow_traj->times.back(), fast_traj->times.back());

  const Eigen::VectorXd v_max = scene->getVelocityLimitVectors("arm")->second * 0.5;
  const Eigen::VectorXd a_max = scene->getAccelerationLimitVectors("arm")->second * 0.5;
  const Eigen::VectorXd j_max = scene->getJerkLimitVectors("arm")->second * 0.5;
  expectTrajectoryWithinLimits(*slow_traj, v_max, a_max, j_max);

  RuckigOptions min_dur_opts;
  min_dur_opts.dt = 0.01;
  min_dur_opts.minimum_duration = fast_traj->times.back() + 1.0;
  const auto min_dur_traj = gen.generate(start, target, min_dur_opts);
  ASSERT_TRUE(min_dur_traj.has_value()) << min_dur_traj.error();
  EXPECT_NEAR(min_dur_traj->times.back(), *min_dur_opts.minimum_duration, 1e-3);
}

TEST(RuckigTest, SynchronizationModesAndDiscreteDuration) {
  auto scene = loadUr5Scene();
  TrajectoryGeneratorRuckig gen(scene, "arm");

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration target;
  target.positions = Eigen::VectorXd(6);
  target.positions << 0.9, 0.2, 0.6, 0.1, 0.4, 0.0;

  for (const auto sync : {RuckigSynchronization::Time, RuckigSynchronization::TimeIfNecessary,
                          RuckigSynchronization::Phase, RuckigSynchronization::None}) {
    RuckigOptions opts;
    opts.dt = 0.02;
    opts.synchronization = sync;
    const auto traj = gen.generate(start, target, opts);
    ASSERT_TRUE(traj.has_value()) << traj.error();
    EXPECT_TRUE(traj->positions.back().isApprox(target.positions, kTol));
  }

  RuckigOptions discrete_opts;
  discrete_opts.dt = 0.05;
  discrete_opts.duration_discretization = RuckigDurationDiscretization::Discrete;
  const auto discrete_traj = gen.generate(start, target, discrete_opts);
  ASSERT_TRUE(discrete_traj.has_value()) << discrete_traj.error();
  const double duration = discrete_traj->times.back();
  const double steps = duration / discrete_opts.dt;
  EXPECT_NEAR(steps, std::round(steps), 1e-6);
}

TEST(RuckigTest, VelocityControlEmergencyStop) {
  auto scene = loadUr5Scene();
  RuckigOptions opts;
  opts.dt = 0.01;
  opts.control_interface = RuckigControlInterface::Velocity;
  TrajectoryGeneratorRuckig gen(scene, "arm", opts);

  JointConfiguration start;
  start.velocities = Eigen::VectorXd::Constant(6, 0.8);
  start.accelerations = Eigen::VectorXd::Zero(6);

  JointConfiguration target;
  target.velocities = Eigen::VectorXd::Zero(6);
  target.accelerations = Eigen::VectorXd::Zero(6);

  const auto traj = gen.generate(start, target);
  ASSERT_TRUE(traj.has_value()) << traj.error();
  EXPECT_TRUE(traj->velocities.front().isApprox(start.velocities, kTol));
  EXPECT_TRUE(traj->velocities.back().isZero(kTol));
  EXPECT_TRUE(traj->accelerations.back().isZero(kTol));

  const auto v_max = scene->getVelocityLimitVectors("arm")->second;
  const auto a_max = scene->getAccelerationLimitVectors("arm")->second;
  const auto j_max = scene->getJerkLimitVectors("arm")->second;
  expectTrajectoryWithinLimits(*traj, v_max, a_max, j_max);
}

TEST(RuckigTest, ContinuousJointShortestPathAndOnlineWrap) {
  auto scene = loadKinovaScene();
  RuckigOptions opts;
  opts.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "manipulator", opts);

  const auto group_info = scene->getJointGroupInfo("manipulator").value();
  const Eigen::Index nq = group_info.q_indices.size();
  const size_t nv = gen.getDofs();
  ASSERT_GT(nq, static_cast<Eigen::Index>(nv));  // Kinova has continuous joints.

  // Start at +pi - 0.1 and move to -pi + 0.1 (shortest path is +0.2 rad, not -6.08 rad).
  Eigen::VectorXd start_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(nv));
  Eigen::VectorXd target_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(nv));
  start_collapsed[0] = std::numbers::pi - 0.1;
  target_collapsed[0] = -std::numbers::pi + 0.1;

  JointConfiguration start;
  start.positions = expandContinuousJointPositions(*scene, "manipulator", start_collapsed).value();
  JointConfiguration target;
  target.positions =
      expandContinuousJointPositions(*scene, "manipulator", target_collapsed).value();

  const auto traj = gen.generate(start, target);
  ASSERT_TRUE(traj.has_value()) << traj.error();
  // Moving 0.2 rad should be much faster than rotating nearly 2*pi.
  EXPECT_LT(traj->times.back(), 2.0);
  EXPECT_TRUE(traj->positions.back().isApprox(target.positions, kTol));

  // Verify unit-circle norm of the continuous joint's (cos, sin) pair along the path.
  for (const auto& q : traj->positions) {
    EXPECT_NEAR(q.segment<2>(0).norm(), 1.0, 1e-6);
  }

  // Verify online update() crosses +/-pi cleanly without spurious recalculations.
  gen.reset();
  JointConfiguration current = start;
  int recalcs = 0;
  RuckigStepResult step;
  for (int i = 0; i < 1000; ++i) {
    const auto maybe_step = gen.update(current, target);
    ASSERT_TRUE(maybe_step.has_value()) << maybe_step.error();
    step = maybe_step.value();
    if (step.new_calculation) {
      ++recalcs;
    }
    EXPECT_NEAR(step.state.positions.segment<2>(0).norm(), 1.0, 1e-6);
    current = step.state;
    if (step.status == RuckigStatus::Finished) {
      break;
    }
  }
  EXPECT_EQ(step.status, RuckigStatus::Finished);
  EXPECT_EQ(recalcs, 1);
}

TEST(RuckigTest, OnlineUpdateAndMidMotionRetarget) {
  auto scene = loadUr5Scene();
  RuckigOptions opts;
  opts.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "arm", opts);

  JointConfiguration current;
  current.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration target_a;
  target_a.positions = Eigen::VectorXd::Constant(6, 0.8);
  JointConfiguration target_b;
  target_b.positions = Eigen::VectorXd::Constant(6, -0.4);

  const auto v_max = scene->getVelocityLimitVectors("arm")->second;
  const auto a_max = scene->getAccelerationLimitVectors("arm")->second;
  const auto j_max = scene->getJerkLimitVectors("arm")->second;

  RuckigStepResult step;
  bool switched = false;
  int recalc_count = 0;
  Eigen::VectorXd prev_acc = Eigen::VectorXd::Zero(6);
  for (int i = 0; i < 2000; ++i) {
    const auto& active_target = (i >= 25) ? target_b : target_a;
    if (i == 25) {
      switched = true;
    }
    const auto maybe_step = gen.update(current, active_target);
    ASSERT_TRUE(maybe_step.has_value()) << maybe_step.error();
    step = maybe_step.value();
    if (step.new_calculation) {
      ++recalc_count;
    }
    if (i == 0) {
      EXPECT_TRUE(step.new_calculation);
    } else if (i == 25) {
      EXPECT_TRUE(step.new_calculation);
    } else if (i == 10) {
      EXPECT_FALSE(step.new_calculation);
    }

    for (Eigen::Index d = 0; d < 6; ++d) {
      EXPECT_LE(std::abs(step.state.velocities[d]), v_max[d] + kTol);
      EXPECT_LE(std::abs(step.state.accelerations[d]), a_max[d] + kTol);
      const double jerk = std::abs(step.state.accelerations[d] - prev_acc[d]) / opts.dt;
      EXPECT_LE(jerk, j_max[d] + kJerkTol);
    }
    prev_acc = step.state.accelerations;
    current = step.state;
    if (switched && step.status == RuckigStatus::Finished) {
      break;
    }
  }

  EXPECT_EQ(step.status, RuckigStatus::Finished);
  EXPECT_EQ(recalc_count, 2);
  EXPECT_TRUE(step.state.positions.isApprox(target_b.positions, kTol));

  // reset() must trigger a fresh calculation on the next call.
  gen.reset();
  const auto after_reset = gen.update(current, target_b);
  ASSERT_TRUE(after_reset.has_value()) << after_reset.error();
  EXPECT_TRUE(after_reset->new_calculation);
}

TEST(RuckigTest, PositionLimitCheckDetectsOvershoot) {
  auto scene = loadUr5Scene();
  const auto pos_upper = scene->getPositionLimitVectors("arm", true)->second;

  // Start near the upper limit with high positive velocity so braking overshoots the limit.
  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  start.positions[0] = pos_upper[0] - 0.05;
  start.velocities = Eigen::VectorXd::Zero(6);
  start.velocities[0] = 2.5;

  JointConfiguration target;
  target.positions = start.positions;

  RuckigOptions checked_opts;
  checked_opts.check_position_limits = true;
  TrajectoryGeneratorRuckig gen(scene, "arm", checked_opts);
  const auto failed = gen.generate(start, target);
  EXPECT_FALSE(failed.has_value());

  RuckigOptions unchecked_opts;
  unchecked_opts.check_position_limits = false;
  const auto ok = gen.generate(start, target, unchecked_opts);
  EXPECT_TRUE(ok.has_value()) << ok.error();
}

TEST(RuckigTest, CollisionCheckingInGenerate) {
  auto scene = loadUr5Scene();
  RuckigOptions opts;
  opts.dt = 0.02;
  opts.check_collisions = true;
  TrajectoryGeneratorRuckig gen(scene, "arm", opts);

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration target;
  target.positions = Eigen::VectorXd::Zero(6);
  target.positions[0] = 0.4;

  // Free-space trajectory succeeds.
  const auto ok = gen.generate(start, target);
  ASSERT_TRUE(ok.has_value()) << ok.error();

  // Add a large obstacle covering the robot at the target configuration.
  const auto ee_pose =
      scene->forwardKinematics(scene->toFullJointPositions("arm", target.positions), "tool0");
  ASSERT_TRUE(scene
                  ->addBoxGeometry("blocking_box", "universe", Box(0.5, 0.5, 0.5), ee_pose,
                                   Eigen::Vector4d(1.0, 0.0, 0.0, 1.0))
                  .has_value());

  const auto colliding = gen.generate(start, target);
  EXPECT_FALSE(colliding.has_value());
}

TEST(RuckigTest, UnsetJerkLimitsRequireOverride) {
  auto scene = loadUr5Scene(/*load_limits=*/false);
  TrajectoryGeneratorRuckig gen(scene, "arm");

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  JointConfiguration target;
  target.positions = Eigen::VectorXd::Constant(6, 0.3);

  const auto missing = gen.generate(start, target);
  EXPECT_FALSE(missing.has_value());

  RuckigOptions with_overrides;
  with_overrides.max_velocity = Eigen::VectorXd::Constant(6, 1.0);
  with_overrides.max_acceleration = Eigen::VectorXd::Constant(6, 2.0);
  with_overrides.max_jerk = Eigen::VectorXd::Constant(6, 10.0);
  const auto ok = gen.generate(start, target, with_overrides);
  ASSERT_TRUE(ok.has_value()) << ok.error();
}

TEST(RuckigTest, PlanarJointOfflineTrajectoryAndBodyFrameVelocities) {
  const std::string urdf = R"(<robot name="base">
    <link name="world"/>
    <link name="base"/>
    <joint name="base_joint" type="planar">
      <parent link="world"/>
      <child link="base"/>
    </joint>
    <link name="arm"/>
    <joint name="arm_joint" type="revolute">
      <parent link="base"/>
      <child link="arm"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.14" upper="3.14" effort="1.0" velocity="1.0"/>
    </joint>
  </robot>)";
  auto scene = std::make_shared<Scene>("planar_scene", loadUrdfSceneDescriptionFromXml(urdf, {}));
  scene->importJointLimitsFromConfig(YAML::Load(R"(
    joint_limits:
      base_joint:
        max_velocity: [1.0, 0.8, 1.5]
        max_acceleration: [1.0, 1.0, 2.0]
        max_jerk: [4.0, 4.0, 6.0]
      arm_joint:
        max_acceleration: [2.0]
        max_jerk: [8.0])"));

  RuckigOptions opts;
  opts.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "", opts);
  EXPECT_EQ(gen.getDofs(), 4u);
  EXPECT_EQ(gen.getJointNames().size(), 2u);

  // Planar positions are (x, y, cos(theta), sin(theta)), followed by the arm joint.
  JointConfiguration start;
  start.positions = Eigen::Vector<double, 5>(0.0, 0.0, 1.0, 0.0, 0.0);
  JointConfiguration target;
  target.positions = Eigen::Vector<double, 5>(1.5, 0.5, 0.0, 1.0, 0.8);

  const auto traj = gen.generate(start, target);
  ASSERT_TRUE(traj.has_value()) << traj.error();
  EXPECT_TRUE(traj->positions.front().isApprox(start.positions, kTol));
  EXPECT_TRUE(traj->positions.back().isApprox(target.positions, kTol));
  EXPECT_TRUE(traj->velocities.back().isZero(kTol));
  EXPECT_TRUE(traj->accelerations.back().isZero(kTol));

  double max_fd_err = 0.0;
  for (size_t i = 0; i + 1 < traj->times.size(); ++i) {
    EXPECT_NEAR(traj->positions[i].segment<2>(2).norm(), 1.0, 1e-6);
    const double dt = traj->times[i + 1] - traj->times[i];
    if (dt < 1e-6) {
      continue;
    }
    const Eigen::VectorXd fd = scene->difference(traj->positions[i], traj->positions[i + 1]) / dt;
    const Eigen::VectorXd mid = 0.5 * (traj->velocities[i] + traj->velocities[i + 1]);
    max_fd_err = std::max(max_fd_err, (fd - mid).cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_fd_err, 1e-2);

  // Heading wrap across +/-pi takes the short path.
  const double th0 = std::numbers::pi - 0.1;
  const double th1 = -std::numbers::pi + 0.1;
  JointConfiguration wrap_start;
  wrap_start.positions = Eigen::Vector<double, 5>(0.0, 0.0, std::cos(th0), std::sin(th0), 0.0);
  JointConfiguration wrap_target;
  wrap_target.positions = Eigen::Vector<double, 5>(0.0, 0.0, std::cos(th1), std::sin(th1), 0.0);
  const auto wrap_traj = gen.generate(wrap_start, wrap_target);
  ASSERT_TRUE(wrap_traj.has_value()) << wrap_traj.error();
  EXPECT_LT(wrap_traj->times.back(), 2.0);
  EXPECT_TRUE(wrap_traj->positions.back().isApprox(wrap_target.positions, kTol));
}

TEST(RuckigTest, PlanarJointOnlineUpdateAndEStop) {
  const std::string urdf = R"(<robot name="base">
    <link name="world"/>
    <link name="base"/>
    <joint name="base_joint" type="planar">
      <parent link="world"/>
      <child link="base"/>
    </joint>
    <link name="arm"/>
    <joint name="arm_joint" type="revolute">
      <parent link="base"/>
      <child link="arm"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.14" upper="3.14" effort="1.0" velocity="1.0"/>
    </joint>
  </robot>)";
  auto scene = std::make_shared<Scene>("planar_scene", loadUrdfSceneDescriptionFromXml(urdf, {}));
  scene->importJointLimitsFromConfig(YAML::Load(R"(
    joint_limits:
      base_joint:
        max_velocity: [1.0, 0.8, 1.5]
        max_acceleration: [1.0, 1.0, 2.0]
        max_jerk: [4.0, 4.0, 6.0]
      arm_joint:
        max_acceleration: [2.0]
        max_jerk: [8.0])"));

  RuckigOptions opts;
  opts.dt = 0.01;
  TrajectoryGeneratorRuckig gen(scene, "", opts);

  JointConfiguration current;
  current.positions = Eigen::Vector<double, 5>(0.0, 0.0, 1.0, 0.0, 0.0);
  current.velocities = Eigen::Vector<double, 4>(0.3, -0.1, 0.2, 0.1);
  current.accelerations = Eigen::VectorXd::Zero(4);

  JointConfiguration target;
  target.positions = Eigen::Vector<double, 5>(1.0, 0.4, 0.0, 1.0, 0.5);

  int recalc_count = 0;
  RuckigStepResult step;
  for (int i = 0; i < 1500; ++i) {
    const auto maybe_step = gen.update(current, target);
    ASSERT_TRUE(maybe_step.has_value()) << maybe_step.error();
    step = maybe_step.value();
    if (step.new_calculation) {
      ++recalc_count;
    }
    EXPECT_NEAR(step.state.positions.segment<2>(2).norm(), 1.0, 1e-6);
    current = step.state;
    if (step.status == RuckigStatus::Finished) {
      break;
    }
  }
  EXPECT_EQ(step.status, RuckigStatus::Finished);
  EXPECT_EQ(recalc_count, 1);
  EXPECT_TRUE(step.state.positions.isApprox(target.positions, kTol));

  // Smooth E-STOP in velocity mode from non-zero body velocity.
  RuckigOptions vel_opts = opts;
  vel_opts.control_interface = RuckigControlInterface::Velocity;
  ASSERT_TRUE(gen.setOptions(vel_opts).has_value());

  current.velocities = Eigen::Vector<double, 4>(0.5, -0.2, 0.4, 0.3);
  current.accelerations = Eigen::VectorXd::Zero(4);
  JointConfiguration stop_target;
  stop_target.velocities = Eigen::VectorXd::Zero(4);
  stop_target.accelerations = Eigen::VectorXd::Zero(4);

  int stop_recalcs = 0;
  for (int i = 0; i < 1000; ++i) {
    const auto maybe_step = gen.update(current, stop_target);
    ASSERT_TRUE(maybe_step.has_value()) << maybe_step.error();
    step = maybe_step.value();
    if (step.new_calculation) {
      ++stop_recalcs;
    }
    current = step.state;
    if (step.status == RuckigStatus::Finished) {
      break;
    }
  }
  EXPECT_EQ(step.status, RuckigStatus::Finished);
  EXPECT_EQ(stop_recalcs, 1);
  EXPECT_TRUE(step.state.velocities.isZero(kTol));
}

TEST(RuckigTest, EdgeCasesAndInvalidInputs) {
  auto scene = loadUr5Scene();
  TrajectoryGeneratorRuckig gen(scene, "arm");

  JointConfiguration start;
  start.positions = Eigen::VectorXd::Zero(6);
  const auto zero_traj = gen.generate(start, start);
  ASSERT_TRUE(zero_traj.has_value()) << zero_traj.error();
  EXPECT_EQ(zero_traj->times.size(), 1u);
  EXPECT_DOUBLE_EQ(zero_traj->times[0], 0.0);

  JointConfiguration bad_names;
  bad_names.joint_names = {"wrong_joint"};
  bad_names.positions = Eigen::VectorXd::Zero(6);
  EXPECT_FALSE(gen.generate(bad_names, start).has_value());

  JointConfiguration bad_pos;
  bad_pos.positions = Eigen::VectorXd::Zero(3);
  EXPECT_FALSE(gen.generate(bad_pos, start).has_value());

  JointConfiguration bad_vel;
  bad_vel.positions = Eigen::VectorXd::Zero(6);
  bad_vel.velocities = Eigen::VectorXd::Zero(2);
  EXPECT_FALSE(gen.generate(bad_vel, start).has_value());

  RuckigOptions bad_opts;
  bad_opts.dt = -0.01;
  EXPECT_FALSE(gen.setOptions(bad_opts).has_value());
  EXPECT_FALSE(gen.generate(start, start, bad_opts).has_value());
}

}  // namespace roboplan
