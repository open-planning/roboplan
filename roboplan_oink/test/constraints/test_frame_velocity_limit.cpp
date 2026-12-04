#include <algorithm>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <stdexcept>

#include <Eigen/Dense>
#include <pinocchio/spatial/explog.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_oink/constraints/frame_velocity_limit.hpp>
#include <roboplan_oink/constraints/velocity_limit.hpp>
#include <roboplan_oink/optimal_ik.hpp>
#include <roboplan_oink/tasks/frame.hpp>
#include <test_utils.hpp>

namespace roboplan {

namespace {

constexpr double kDt = 0.01;

/// The twist of `frame` from q0 to q1 over one step, times dt: [Δp, log3(R1 R0^T)] of its pose
/// relative to `base_frame`, along the base frame's axes (world axes if empty).
Eigen::Matrix<double, 6, 1> frameDisplacement(const Scene& scene, const Eigen::VectorXd& q0,
                                              const Eigen::VectorXd& q1, const std::string& frame,
                                              const std::string& base_frame = "") {
  const Eigen::Matrix4d T0 = scene.forwardKinematics(q0, frame, base_frame);
  const Eigen::Matrix4d T1 = scene.forwardKinematics(q1, frame, base_frame);
  Eigen::Matrix<double, 6, 1> displacement;
  displacement << T1.topRightCorner<3, 1>() - T0.topRightCorner<3, 1>(),
      pinocchio::log3(
          Eigen::Matrix3d(T1.topLeftCorner<3, 3>() * T0.topLeftCorner<3, 3>().transpose()));
  return displacement;
}

}  // namespace

class FrameVelocityLimitTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const auto description =
        loadUrdfSceneDescription(model_prefix / "ur_robot_model" / "ur5_gripper.urdf",
                                 {example_models::get_package_share_dir()});
    scene_ = std::make_shared<Scene>("test_scene", description);
    scene_->importJointLimitsFromConfig(
        loadJointLimitsConfig(model_prefix / "ur_robot_model" / "ur5_config.yaml"));
    if (const auto imported =
            scene_->importSrdf(loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.srdf"));
        !imported) {
      throw std::runtime_error(imported.error());
    }
    oink_ = std::make_shared<Oink>(*scene_, "arm");
    q_ = Eigen::VectorXd::Zero(scene_->getModel().nq);
    q_.head(6) << 0.3, -1.2, 1.4, -1.0, -1.5, 0.2;
    scene_->setJointPositions(q_);
  }

  /// Steps a FrameTask toward a target 0.5 m away from the current tool position, and returns
  /// the configurations visited.
  std::vector<Eigen::VectorXd>
  stepTowardFarTarget(const std::vector<std::shared_ptr<Constraints>>& constraints, int num_steps) {
    CartesianConfiguration target;
    target.tip_frame = "tool0";
    target.tform = scene_->forwardKinematics(q_, "tool0");
    target.tform.topRightCorner<3, 1>() += Eigen::Vector3d(0.3, -0.3, 0.3);
    std::vector<std::shared_ptr<Task>> tasks = {
        std::make_shared<FrameTask>(*oink_, *scene_, target)};

    std::vector<Eigen::VectorXd> configurations = {q_};
    Eigen::VectorXd delta_q(oink_->num_variables);
    Eigen::VectorXd delta_q_full = Eigen::VectorXd::Zero(scene_->getModel().nv);
    for (int i = 0; i < num_steps; ++i) {
      const Eigen::VectorXd& q = configurations.back();
      EXPECT_TRUE(oink_->solveIk(q, tasks, constraints, {}, delta_q, 1e-6));
      delta_q_full(oink_->v_indices) = delta_q;
      configurations.push_back(scene_->integrate(q, delta_q_full));
    }
    return configurations;
  }

  std::shared_ptr<Scene> scene_;
  std::shared_ptr<Oink> oink_;
  Eigen::VectorXd q_;
};

TEST_F(FrameVelocityLimitTest, InvalidArgumentsThrow) {
  const Eigen::Matrix<double, 6, 1> v_max = Eigen::Matrix<double, 6, 1>::Ones();
  EXPECT_THROW(FrameVelocityLimit(*oink_, *scene_, "not_a_frame", kDt, v_max), std::runtime_error);
  EXPECT_THROW(FrameVelocityLimit(*oink_, *scene_, "tool0", 0.0, v_max), std::invalid_argument);
  Eigen::Matrix<double, 6, 1> negative = v_max;
  negative(4) = -1.0;
  EXPECT_THROW(FrameVelocityLimit(*oink_, *scene_, "tool0", kDt, negative), std::invalid_argument);
  Eigen::Matrix<double, 6, 1> nan = v_max;
  nan(2) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(FrameVelocityLimit(*oink_, *scene_, "tool0", kDt, nan), std::invalid_argument);
  EXPECT_THROW(FrameVelocityLimit(*oink_, *scene_, "tool0", kDt, v_max, "not_a_frame"),
               std::runtime_error);
}

TEST_F(FrameVelocityLimitTest, BoundsScaleWithDt) {
  Eigen::Matrix<double, 6, 1> v_max;
  v_max << 0.1, 0.2, 0.3, 1.0, kInfinity, 3.0;
  FrameVelocityLimit constraint(*oink_, *scene_, "tool0", kDt, v_max);
  EXPECT_EQ(constraint.getNumConstraints(posed(*oink_, *scene_)), 6);

  Eigen::MatrixXd G(6, oink_->num_variables);
  Eigen::VectorXd lower(6), upper(6);
  ASSERT_TRUE(constraint.computeQpConstraints(posed(*oink_, *scene_), G, lower, upper));
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(upper(i), kDt * v_max(i));
    EXPECT_DOUBLE_EQ(lower(i), -kDt * v_max(i));
  }
}

TEST_F(FrameVelocityLimitTest, ConstraintMatrixMatchesFiniteDifference) {
  FrameVelocityLimit constraint(*oink_, *scene_, "tool0", kDt, Eigen::Matrix<double, 6, 1>::Ones());
  Eigen::MatrixXd G(6, oink_->num_variables);
  Eigen::VectorXd lower(6), upper(6);
  ASSERT_TRUE(constraint.computeQpConstraints(posed(*oink_, *scene_), G, lower, upper));

  // A small joint displacement of the group moves the tool by G * dq, in world-aligned axes.
  const Eigen::VectorXd dq = 1e-6 * Eigen::VectorXd::Random(oink_->num_variables);
  Eigen::VectorXd dq_full = Eigen::VectorXd::Zero(scene_->getModel().nv);
  dq_full(oink_->v_indices) = dq;
  const Eigen::VectorXd q1 = scene_->integrate(q_, dq_full);
  const Eigen::Matrix<double, 6, 1> displacement = frameDisplacement(*scene_, q_, q1, "tool0");
  EXPECT_TRUE(displacement.isApprox(G * dq, 1e-4)) << displacement.transpose() << "\n"
                                                   << (G * dq).transpose();
}

TEST_F(FrameVelocityLimitTest, MismatchedWorkspaceSize) {
  FrameVelocityLimit constraint(*oink_, *scene_, "tool0", kDt, Eigen::Matrix<double, 6, 1>::Ones());
  Eigen::MatrixXd G(6, oink_->num_variables + 1);
  Eigen::VectorXd lower(6), upper(6);
  EXPECT_FALSE(constraint.computeQpConstraints(posed(*oink_, *scene_), G, lower, upper));

  Eigen::MatrixXd G_ok(6, oink_->num_variables);
  Eigen::VectorXd short_bounds(5);
  EXPECT_FALSE(constraint.computeQpConstraints(posed(*oink_, *scene_), G_ok, short_bounds, upper));
}

TEST_F(FrameVelocityLimitTest, LimitsToolSpeedTowardFarTarget) {
  // Without a Cartesian limit, the first steps toward a far target move the tool quickly.
  const std::vector<Eigen::VectorXd> unlimited = stepTowardFarTarget({}, 1);
  const double max_linear = 0.2;   // m/s per axis
  const double max_angular = 0.5;  // rad/s per axis
  ASSERT_GT(frameDisplacement(*scene_, unlimited[0], unlimited[1], "tool0")
                .head<3>()
                .cwiseAbs()
                .maxCoeff(),
            10.0 * kDt * max_linear);

  Eigen::Matrix<double, 6, 1> v_max;
  v_max << Eigen::Vector3d::Constant(max_linear), Eigen::Vector3d::Constant(max_angular);
  const std::vector<std::shared_ptr<Constraints>> constraints = {
      std::make_shared<FrameVelocityLimit>(*oink_, *scene_, "tool0", kDt, v_max)};
  const std::vector<Eigen::VectorXd> limited = stepTowardFarTarget(constraints, 50);

  const Eigen::Vector3d start =
      scene_->forwardKinematics(limited.front(), "tool0").topRightCorner<3, 1>();
  for (size_t i = 1; i < limited.size(); ++i) {
    const Eigen::Matrix<double, 6, 1> displacement =
        frameDisplacement(*scene_, limited[i - 1], limited[i], "tool0");
    // Up to the linearization error of one small step.
    for (int axis = 0; axis < 6; ++axis) {
      EXPECT_LE(std::abs(displacement(axis)), 1.01 * kDt * v_max(axis))
          << "step " << i << ", axis " << axis;
    }
  }
  // The tool still makes progress toward the target, at the limited speed.
  const Eigen::Vector3d end =
      scene_->forwardKinematics(limited.back(), "tool0").topRightCorner<3, 1>();
  EXPECT_GT((end - start).dot(Eigen::Vector3d(1.0, -1.0, 1.0).normalized()),
            0.5 * 50 * kDt * max_linear);
}

TEST_F(FrameVelocityLimitTest, LooseLimitDoesNotChangeTheSolution) {
  const std::vector<Eigen::VectorXd> unlimited = stepTowardFarTarget({}, 5);
  const std::vector<std::shared_ptr<Constraints>> constraints = {
      std::make_shared<FrameVelocityLimit>(*oink_, *scene_, "tool0", kDt,
                                           Eigen::Matrix<double, 6, 1>::Constant(1e3))};
  const std::vector<Eigen::VectorXd> limited = stepTowardFarTarget(constraints, 5);
  for (size_t i = 0; i < limited.size(); ++i) {
    EXPECT_TRUE(limited[i].isApprox(unlimited[i], 1e-6)) << "step " << i;
  }
}

TEST_F(FrameVelocityLimitTest, CombinesWithJointVelocityLimit) {
  // Both limits hold at once: each step satisfies the joint and the Cartesian bound.
  const Eigen::VectorXd joint_v_max = Eigen::VectorXd::Constant(oink_->num_variables, 0.5);
  Eigen::Matrix<double, 6, 1> v_max;
  v_max << Eigen::Vector3d::Constant(0.1), Eigen::Vector3d::Constant(kInfinity);
  const std::vector<std::shared_ptr<Constraints>> constraints = {
      std::make_shared<VelocityLimit>(*oink_, kDt, joint_v_max),
      std::make_shared<FrameVelocityLimit>(*oink_, *scene_, "tool0", kDt, v_max)};
  const std::vector<Eigen::VectorXd> configurations = stepTowardFarTarget(constraints, 20);
  for (size_t i = 1; i < configurations.size(); ++i) {
    const Eigen::VectorXd step =
        scene_->difference(configurations[i - 1], configurations[i])(oink_->v_indices);
    // Up to the QP solver's absolute tolerance (OinkSettings::eps_abs).
    EXPECT_LE(step.cwiseAbs().maxCoeff(), kDt * 0.5 + 1e-6) << "step " << i;
    const Eigen::Matrix<double, 6, 1> displacement =
        frameDisplacement(*scene_, configurations[i - 1], configurations[i], "tool0");
    EXPECT_LE(displacement.head<3>().cwiseAbs().maxCoeff(), 1.01 * kDt * 0.1) << "step " << i;
  }
}

TEST_F(FrameVelocityLimitTest, UniverseBaseFrameIsTheDefault) {
  const Eigen::Matrix<double, 6, 1> v_max = Eigen::Matrix<double, 6, 1>::Ones();
  FrameVelocityLimit world_limit(*oink_, *scene_, "tool0", kDt, v_max);
  FrameVelocityLimit universe_limit(*oink_, *scene_, "tool0", kDt, v_max, "universe");
  EXPECT_TRUE(world_limit.base_frame.empty());
  EXPECT_FALSE(world_limit.base_frame_id.has_value());
  EXPECT_EQ(universe_limit.base_frame, "universe");

  Eigen::MatrixXd G_world(6, oink_->num_variables), G_universe(6, oink_->num_variables);
  Eigen::VectorXd lower(6), upper(6);
  ASSERT_TRUE(world_limit.computeQpConstraints(posed(*oink_, *scene_), G_world, lower, upper));
  ASSERT_TRUE(
      universe_limit.computeQpConstraints(posed(*oink_, *scene_), G_universe, lower, upper));
  EXPECT_TRUE(G_universe.isApprox(G_world, 1e-12));
}

TEST_F(FrameVelocityLimitTest, BaseFrameMatrixMatchesFiniteDifference) {
  // A moving base: the upper arm, which the shoulder pan and lift joints carry with the tool.
  FrameVelocityLimit constraint(*oink_, *scene_, "tool0", kDt, Eigen::Matrix<double, 6, 1>::Ones(),
                                "upper_arm_link");
  Eigen::MatrixXd G(6, oink_->num_variables);
  Eigen::VectorXd lower(6), upper(6);
  ASSERT_TRUE(constraint.computeQpConstraints(posed(*oink_, *scene_), G, lower, upper));

  // A small joint displacement moves the tool relative to the upper arm by G * dq, along the
  // upper arm's axes.
  const Eigen::VectorXd dq = 1e-6 * Eigen::VectorXd::Random(oink_->num_variables);
  Eigen::VectorXd dq_full = Eigen::VectorXd::Zero(scene_->getModel().nv);
  dq_full(oink_->v_indices) = dq;
  const Eigen::VectorXd q1 = scene_->integrate(q_, dq_full);
  const Eigen::Matrix<double, 6, 1> displacement =
      frameDisplacement(*scene_, q_, q1, "tool0", "upper_arm_link");
  EXPECT_TRUE(displacement.isApprox(G * dq, 1e-4)) << displacement.transpose() << "\n"
                                                   << (G * dq).transpose();

  // The shoulder joints (the first two of the arm group) move the tool and the base together.
  EXPECT_LT(G.leftCols(2).cwiseAbs().maxCoeff(), 1e-12) << G;
  EXPECT_GT(G.rightCols(4).cwiseAbs().maxCoeff(), 1e-2) << G;
}

TEST_F(FrameVelocityLimitTest, LimitsToolSpeedRelativeToBaseFrame) {
  const double max_linear = 0.1;  // m/s per axis, relative to the upper arm
  Eigen::Matrix<double, 6, 1> v_max;
  v_max << Eigen::Vector3d::Constant(max_linear), Eigen::Vector3d::Constant(kInfinity);
  const std::vector<std::shared_ptr<Constraints>> constraints = {
      std::make_shared<FrameVelocityLimit>(*oink_, *scene_, "tool0", kDt, v_max, "upper_arm_link")};
  const std::vector<Eigen::VectorXd> configurations = stepTowardFarTarget(constraints, 50);

  double max_world_linear = 0.0;
  for (size_t i = 1; i < configurations.size(); ++i) {
    const Eigen::Matrix<double, 6, 1> relative = frameDisplacement(
        *scene_, configurations[i - 1], configurations[i], "tool0", "upper_arm_link");
    // Up to the linearization error of one small step.
    EXPECT_LE(relative.head<3>().cwiseAbs().maxCoeff(), 1.01 * kDt * max_linear) << "step " << i;
    max_world_linear = std::max(max_world_linear, frameDisplacement(*scene_, configurations[i - 1],
                                                                    configurations[i], "tool0")
                                                      .head<3>()
                                                      .cwiseAbs()
                                                      .maxCoeff());
  }
  // The shoulder joints still move the tool in the world faster than the relative limit.
  EXPECT_GT(max_world_linear, 2.0 * kDt * max_linear);
}

}  // namespace roboplan
