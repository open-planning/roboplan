#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_toppra/linear_blend_path.hpp>
#include <roboplan_toppra/toppra.hpp>

namespace roboplan {

JointPath createTestPathShort() {
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  {
    Eigen::VectorXd point(6);
    point << -1.81545, -2.96566, 1.05139, -1.67655, -1.78886, 1.06137;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.81565, -2.96506, 1.05111, -1.6767, -1.78838, 1.06168;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -3.02021, 0.604097, -0.607038, -2.56699, 1.04115, 2.91201;
    path.positions.push_back(point);
  }
  return path;
}

JointPath createTestPathLong() {
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  {
    Eigen::VectorXd point(6);
    point << -2.39453, 1.58901, -0.244726, 2.55989, -2.87469, 3.13679;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -2.13817, 1.62902, -0.220308, 1.96056, -2.56875, 2.44449;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -2.21516, 1.26655, -0.368015, 1.72299, -1.8913, 1.87397;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.96008, 1.36509, 0.129397, 1.11879, -1.57525, 1.4126;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.80117, 0.903983, 0.753074, 0.986503, -1.04419, 1.14127;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.85521, 1.13646, 1.14821, 0.433204, -0.58247, 0.623983;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.60414, 1.2469, 1.26467, 0.0179813, -0.256215, -0.171222;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.27481, 1.39845, 0.987443, -0.602589, -0.223673, -0.80805;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -0.94548, 1.55, 0.710214, -1.22316, -0.191131, -1.44488;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -0.616148, 1.70156, 0.432985, -1.84373, -0.158589, -2.08171;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -0.286816, 1.85311, 0.155756, -2.4643, -0.126047, -2.71853;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -0.0736738, 1.95119, -0.0236654, -2.86593, -0.104986, -3.13069;
    path.positions.push_back(point);
  }
  return path;
}

JointPath createTestPathWithCollisions() {
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};

  {
    Eigen::VectorXd point(6);
    point << 1.57974, 2.83593, 0.760326, 2.13506, 1.8242, -2.20896;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -0.765589, 1.19361, 0.599109, 2.7477, 1.69345, -1.58946;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << -1.49807, 1.85241, 1.07445, 0.736193, 1.12895, 0.264916;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << 0.209106, 2.43908, 1.76354, -0.905323, 0.0319808, 1.43478;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << 1.55133, 2.6235, 2.05615, 0.0521877, -1.88902, -0.137395;
    path.positions.push_back(point);
  }
  {
    Eigen::VectorXd point(6);
    point << 1.60935, 2.63147, 2.06879, 0.0935765, -1.97206, -0.205353;
    path.positions.push_back(point);
  }
  return path;
}

class RoboPlanToppraTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const auto urdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.urdf";
    const auto srdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.srdf";
    // Load the YAML config so the scene carries realistic joint acceleration limits (the URDF
    // alone has none); the LinearBlend limit-respect test relies on them.
    const auto yaml_path = model_prefix / "ur_robot_model" / "ur5_config.yaml";
    const std::vector<std::filesystem::path> package_paths = {
        example_models::get_package_share_dir()};
    const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
    scene = std::make_shared<Scene>("test_scene", description);
    scene->importJointLimitsFromConfig(loadJointLimitsConfig(yaml_path));
    if (const auto imported = scene->importSrdf(loadTextFile(srdf_path)); !imported) {
      throw std::runtime_error(imported.error());
    }
  }

public:
  // No default constructors, so must be pointers.
  std::shared_ptr<Scene> scene;
};

TEST_F(RoboPlanToppraTest, EmptyPath) {
  JointPath path;
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt});
  ASSERT_FALSE(result.has_value());
  ASSERT_EQ(result.error(), "Path must have at least 2 points.");
}

TEST_F(RoboPlanToppraTest, BadJointNames) {
  auto path = createTestPathShort();
  path.joint_names = {"fr3_joint1", "fr3_joint2"};
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt});
  ASSERT_FALSE(result.has_value());
  ASSERT_EQ(result.error(), "Path joint names do not match the scene joint names.");
}

TEST_F(RoboPlanToppraTest, NegativeDt) {
  auto path = createTestPathShort();
  double dt = -0.1;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt});
  ASSERT_FALSE(result.has_value());
  ASSERT_EQ(result.error(), "dt must be strictly positive.");
}

TEST_F(RoboPlanToppraTest, BadVelocityAccelerationScales) {
  auto path = createTestPathShort();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");

  for (const auto& vel_scale : std::vector<double>{-0.1, 0.0, 1.1}) {
    auto result = toppra.generate(path, {dt, SplineFittingMode::Hermite, vel_scale});
    ASSERT_FALSE(result.has_value());
    ASSERT_EQ(result.error(),
              "Velocity scale must be greater than 0.0 and less than or equal to 1.0.");
  }

  for (const auto& acc_scale : std::vector<double>{-0.1, 0.0, 1.1}) {
    auto result =
        toppra.generate(path, {dt, SplineFittingMode::Hermite, /* vel_scale */ 0.5, acc_scale});
    ASSERT_FALSE(result.has_value());
    ASSERT_EQ(result.error(),
              "Acceleration scale must be greater than 0.0 and less than or equal to 1.0.");
  }
}

TEST_F(RoboPlanToppraTest, BadVelocityAccelerationLimits) {
  for (const std::string limit_type : {"max_velocity", "max_acceleration"}) {
    for (const std::string value : {"0.0", "-1.0"}) {
      auto bad_scene = scene->clone();
      bad_scene->importJointLimitsFromConfig(
          YAML::Load("joint_limits:\n  elbow_joint:\n    " + limit_type + ": [" + value + "]"));
      EXPECT_THROW(PathParameterizerTOPPRA(std::move(bad_scene), "arm"), std::runtime_error)
          << limit_type << " = " << value;
    }
  }
}

TEST_F(RoboPlanToppraTest, ShortPathHermite) {
  auto path = createTestPathShort();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::Hermite});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, LongPathHermite) {
  auto path = createTestPathLong();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::Hermite});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, ShortPathCubic) {
  auto path = createTestPathShort();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::Cubic});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, LongPathCubic) {
  auto path = createTestPathLong();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::Cubic});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, LongPathAdaptive) {
  auto path = createTestPathLong();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::Adaptive});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, AdaptiveWithCollidingFinalWaypoint) {
  auto path = createTestPathShort();
  const auto q_indices = scene->getJointGroupInfo("arm").value().q_indices;
  scene->setRngSeed(1234);
  Eigen::VectorXd q_full = scene->randomPositions();
  while (!scene->hasCollisions(q_full)) {
    q_full = scene->randomPositions();
  }
  path.positions.back() = q_full(q_indices);

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {0.01, SplineFittingMode::Adaptive});
  ASSERT_TRUE(result.has_value()) << result.error();
}

TEST_F(RoboPlanToppraTest, CollisionCheckWithReferenceConfiguration) {
  ASSERT_TRUE(scene->addGroup("wrist", {"wrist_1_joint", "wrist_2_joint", "wrist_3_joint"}));

  const Eigen::VectorXd q_blocked{{1.5, -1.2, 1.5, -1.9, -1.57, 0.0}};
  Eigen::VectorXd q_clear = q_blocked;
  q_clear[0] -= std::numbers::pi;
  Eigen::Matrix4d obstacle_tform = Eigen::Matrix4d::Identity();
  obstacle_tform.topRightCorner<3, 1>() =
      scene->forwardKinematics(q_blocked, "forearm_link").topRightCorner<3, 1>();
  ASSERT_TRUE(scene->addBoxGeometry("obstacle", "universe", Box(0.15, 0.15, 0.15), obstacle_tform,
                                    Eigen::Vector4d(1.0, 0.0, 0.0, 1.0)));
  ASSERT_TRUE(scene->hasCollisions(q_blocked));
  ASSERT_FALSE(scene->hasCollisions(q_clear));

  JointPath path;
  path.joint_names = {"wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  const Eigen::VectorXd start = q_clear.tail<3>();
  const Eigen::VectorXd goal = Eigen::Vector3d(-1.0, -0.5, 1.0);
  path.positions = {start, 0.5 * (start + goal), goal};

  auto toppra = PathParameterizerTOPPRA(scene, "wrist");
  const TOPPRAOptions cubic{0.01, SplineFittingMode::Cubic};

  scene->setJointPositions(q_clear);
  const auto expected_cubic = toppra.generate(path, cubic);
  ASSERT_TRUE(expected_cubic.has_value()) << expected_cubic.error();
  const auto expected_hermite = toppra.generate(path, {0.01, SplineFittingMode::Hermite});
  ASSERT_TRUE(expected_hermite.has_value()) << expected_hermite.error();
  ASSERT_LT(expected_cubic->times.back(), expected_hermite->times.back());

  scene->setJointPositions(q_blocked);
  const auto blocked = toppra.generate(path, cubic);
  ASSERT_TRUE(blocked.has_value()) << blocked.error();
  EXPECT_DOUBLE_EQ(blocked->times.back(), expected_hermite->times.back());

  const auto cleared = toppra.generate(path, cubic, q_clear);
  ASSERT_TRUE(cleared.has_value()) << cleared.error();
  EXPECT_DOUBLE_EQ(cleared->times.back(), expected_cubic->times.back());
  EXPECT_EQ(scene->getCurrentJointPositions(), q_blocked);

  EXPECT_FALSE(toppra.generate(path, cubic, Eigen::VectorXd::Zero(3)).has_value());
  Eigen::VectorXd q_out_of_limits = q_clear;
  q_out_of_limits[1] = 100.0;
  EXPECT_FALSE(toppra.generate(path, cubic, q_out_of_limits).has_value());
}

TEST_F(RoboPlanToppraTest, ShortPathLinearBlend) {
  auto path = createTestPathShort();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::LinearBlend});
  ASSERT_TRUE(result.has_value());
}

TEST_F(RoboPlanToppraTest, LongPathLinearBlend) {
  auto path = createTestPathLong();
  double dt = 0.01;

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  auto result = toppra.generate(path, {dt, SplineFittingMode::LinearBlend});
  ASSERT_TRUE(result.has_value());
}

namespace {
/// @brief Peak |value| / |limit| ratio across a trajectory's per-step vectors.
double peakRatio(const std::vector<Eigen::VectorXd>& values, const Eigen::VectorXd& limit) {
  double ratio = 0.0;
  for (const auto& value : values) {
    for (Eigen::Index i = 0; i < value.size(); ++i) {
      if (std::abs(limit(i)) > 1e-9) {
        ratio = std::max(ratio, std::abs(value(i)) / std::abs(limit(i)));
      }
    }
  }
  return ratio;
}
}  // namespace

// A densely sampled sharp corner is the input that makes the interpolating cubic spline crawl:
// the spline overshoots near the corner, inflating curvature across the many dense knots. The
// LinearBlend geometry keeps the legs perfectly straight (zero curvature) and rounds the corner
// within a bounded radius, so it should (a) respect the joint acceleration limit and (b) finish
// much faster than the cubic spline. This distills what the Cartesian planner sees per corner.
TEST_F(RoboPlanToppraTest, LinearBlendIsFastAndRespectsLimitsOnSharpCorner) {
  const double dt = 0.01;
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  Eigen::VectorXd q0(6);
  q0 << -1.8, -2.0, 1.0, -1.6, -1.7, 1.0;
  Eigen::VectorXd q_corner(6);
  q_corner << -1.0, -1.2, 0.4, -1.0, -1.1, 0.5;
  Eigen::VectorXd q1(6);
  q1 << -1.4, -1.6, 1.1, -0.4, -1.6, 1.2;  // second leg heads off in a different direction

  // Densely sample each straight leg (collinear points the blend collapses into one segment).
  constexpr int kPerLeg = 75;
  const auto sample_leg = [&](const Eigen::VectorXd& a, const Eigen::VectorXd& b,
                              bool include_end) {
    for (int i = 0; i < kPerLeg + (include_end ? 1 : 0); ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(kPerLeg);
      path.positions.push_back((a + t * (b - a)).eval());
    }
  };
  sample_leg(q0, q_corner, /*include_end=*/false);
  sample_leg(q_corner, q1, /*include_end=*/true);

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  const double max_deviation = 0.05;
  auto blend = toppra.generate(
      path, {dt, SplineFittingMode::LinearBlend, 1.0, 1.0, 10, 0.05, max_deviation});
  auto cubic = toppra.generate(path, {dt, SplineFittingMode::Cubic});
  ASSERT_TRUE(blend.has_value());
  ASSERT_TRUE(cubic.has_value());

  // The blend trajectory respects the joint acceleration limit (a small overshoot is the
  // intrinsic curvature*velocity^2 term on the rounded corner, where path acceleration and
  // centripetal acceleration briefly add).
  const Eigen::VectorXd accel_limit =
      scene->getAccelerationLimitVectors("arm").value().second.cwiseAbs();
  const Eigen::VectorXd vel_limit = scene->getVelocityLimitVectors("arm").value().second.cwiseAbs();
  EXPECT_LT(peakRatio(blend->accelerations, accel_limit), 1.2);
  EXPECT_LT(peakRatio(blend->velocities, vel_limit), 1.05);

  // And it finishes substantially faster than the curvature-sensitive cubic spline.
  EXPECT_LT(blend->times.back(), cubic->times.back());
}

// Geometry: three collinear waypoints reduce to a single straight line (zero curvature).
TEST(LinearBlendPathTest, StraightLineHasZeroCurvature) {
  Eigen::VectorXd a(2), b(2), c(2);
  a << 0.0, 0.0;
  b << 1.0, 0.0;
  c << 2.0, 0.0;
  const toppra::Vectors waypoints = {a, b, c};
  LinearBlendPath path(waypoints, /*max_deviation=*/0.1);

  const auto interval = path.pathInterval();
  EXPECT_NEAR(interval[0], 0.0, 1e-9);
  EXPECT_NEAR(interval[1], 2.0, 1e-9);  // collinear -> exact straight-line distance
  EXPECT_NEAR((path.eval_single(0.0, 0) - a).norm(), 0.0, 1e-9);
  EXPECT_NEAR((path.eval_single(interval[1], 0) - c).norm(), 0.0, 1e-9);
  for (double s = 0.0; s <= interval[1] + 1e-12; s += 0.1) {
    EXPECT_LT(path.eval_single(s, 2).norm(), 1e-9);         // zero curvature
    EXPECT_NEAR(path.eval_single(s, 1).norm(), 1.0, 1e-9);  // unit tangent
  }
}

// Geometry: a 90-degree corner is rounded within max_deviation, with continuous position and
// unit tangent across the line<->arc junctions.
TEST(LinearBlendPathTest, CornerBlendIsContinuousAndBounded) {
  Eigen::VectorXd a(2), b(2), c(2);
  a << 0.0, 0.0;
  b << 1.0, 0.0;
  c << 1.0, 1.0;
  const double max_deviation = 0.1;
  const toppra::Vectors waypoints = {a, b, c};
  LinearBlendPath path(waypoints, max_deviation);

  const auto interval = path.pathInterval();
  EXPECT_NEAR((path.eval_single(0.0, 0) - a).norm(), 0.0, 1e-9);
  EXPECT_NEAR((path.eval_single(interval[1], 0) - c).norm(), 0.0, 1e-9);
  EXPECT_GT(interval[1], 0.0);
  EXPECT_LT(interval[1], 2.0);  // corner is cut, so shorter than the polyline

  const double ds = interval[1] / 400.0;
  Eigen::VectorXd previous = path.eval_single(0.0, 0);
  double min_corner_distance = (previous - b).norm();
  for (double s = ds; s <= interval[1] + 1e-12; s += ds) {
    const auto position = path.eval_single(s, 0);
    EXPECT_LT((position - previous).norm(), 5.0 * ds);      // no positional jumps
    EXPECT_NEAR(path.eval_single(s, 1).norm(), 1.0, 1e-6);  // unit tangent everywhere
    min_corner_distance = std::min(min_corner_distance, (position - b).norm());
    previous = position;
  }
  // The blend's closest approach to the sharp corner equals the requested deviation.
  EXPECT_NEAR(min_corner_distance, max_deviation, 1e-3);
}

TEST(LinearBlendPathTest, RequiresAtLeastTwoWaypoints) {
  Eigen::VectorXd a(2);
  a << 0.0, 0.0;
  const toppra::Vectors waypoints = {a};
  EXPECT_THROW(LinearBlendPath(waypoints, 0.1), std::invalid_argument);
}

// The splines bend hardest at their knots, which the solver's default uniform grid can step over,
// so every mode must still respect the acceleration limit through a sparse cornered path.
TEST_F(RoboPlanToppraTest, SplinesRespectAccelerationLimitsAtKnots) {
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  Eigen::VectorXd q0(6), q_corner(6), q1(6);
  q0 << -1.8, -2.0, 1.0, -1.6, -1.7, 1.0;
  q_corner << -1.0, -1.2, 0.4, -1.0, -1.1, 0.5;
  q1 << -1.4, -1.6, 1.1, -0.4, -1.6, 1.2;
  path.positions = {q0, q_corner, q1};

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  const Eigen::VectorXd accel_limit =
      scene->getAccelerationLimitVectors("arm").value().second.cwiseAbs();
  for (const auto mode :
       {SplineFittingMode::Hermite, SplineFittingMode::Cubic, SplineFittingMode::Adaptive}) {
    const auto result = toppra.generate(path, {0.01, mode});
    ASSERT_TRUE(result.has_value());
    EXPECT_LT(peakRatio(result->accelerations, accel_limit), 1.02)
        << "mode " << static_cast<int>(mode);
  }
}

// A 15 cm straight tool lift resolved by the Cartesian planner. The profile rides the acceleration
// limit along the blend arc, which made the forward pass fail with interpolation discretization.
TEST_F(RoboPlanToppraTest, LinearBlendSolvesWhenRidingTheAccelerationLimit) {
  JointPath path;
  path.joint_names = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                      "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
  Eigen::VectorXd q0(6), q1(6), q2(6);
  q0 << 1.1509636545569641, 0.58097977584493954, -0.93453857194970769, -1.6010512505949699,
      0.1825278208643249, 1.9349500979224299;
  q1 << 1.1509633372292987, 0.49381545118407677, -0.9676909407612645, -1.4807362615841591,
      0.18252795458676488, 1.9349510503546432;
  q2 << 1.1509633328391553, 0.38633108813710165, -0.95942157584555943, -1.3815212389990079,
      0.18252795571420816, 1.9349510270572197;
  path.positions = {q0, q1, q2};

  auto toppra = PathParameterizerTOPPRA(scene, "arm");
  const auto result =
      toppra.generate(path, {0.01, SplineFittingMode::LinearBlend, 1.0, 1.0, 10, 0.05, 0.0025});
  ASSERT_TRUE(result.has_value()) << result.error();
}

// TOPP-RA's path coordinates for a planar joint are world-frame (x, y, theta), but its velocity
// limits, like Pinocchio's velocities, are in the joint's body frame. Driving along world x while
// turning a quarter turn sweeps that motion from the body's x axis onto its slower y axis, so the
// reported velocities must match the body-frame finite differences and respect that limit.
TEST(PlanarToppraTest, LimitsAndReportsPlanarVelocitiesInTheBodyFrame) {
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
      <limit lower="-3.14" upper="3.14" effort="1.0" velocity="0.5"/>
    </joint>
  </robot>)";
  auto scene = std::make_shared<Scene>("planar_scene", loadUrdfSceneDescriptionFromXml(urdf, {}));
  scene->importJointLimitsFromConfig(YAML::Load(R"(
    joint_limits:
      base_joint:
        max_velocity: [1.0, 0.2, 1.0]
        max_acceleration: [0.5, 0.5, 1.0]
      arm_joint:
        max_acceleration: [1.0])"));

  // Planar positions are (x, y, cos(theta), sin(theta)), followed by the arm joint.
  JointPath path;
  path.joint_names = {"base_joint", "arm_joint"};
  path.positions = {Eigen::Vector<double, 5>(0.0, 0.0, 1.0, 0.0, 0.0),
                    Eigen::Vector<double, 5>(2.0, 0.0, 0.0, 1.0, 1.0)};

  auto toppra = PathParameterizerTOPPRA(scene, "");
  const auto result = toppra.generate(path, {0.01, SplineFittingMode::Cubic});
  ASSERT_TRUE(result.has_value()) << result.error();

  const Eigen::VectorXd vel_limit = scene->getVelocityLimitVectors("").value().second.cwiseAbs();
  const Eigen::VectorXd accel_limit =
      scene->getAccelerationLimitVectors("").value().second.cwiseAbs();
  EXPECT_LT(peakRatio(result->velocities, vel_limit), 1.02);
  EXPECT_LT(peakRatio(result->accelerations, accel_limit), 1.02);

  double max_error = 0.0;
  for (size_t i = 0; i + 1 < result->times.size(); ++i) {
    const double dt = result->times.at(i + 1) - result->times.at(i);
    if (dt < 1.0e-6) {
      continue;
    }
    const Eigen::VectorXd finite_difference =
        scene->difference(result->positions.at(i), result->positions.at(i + 1)) / dt;
    const Eigen::VectorXd midpoint =
        0.5 * (result->velocities.at(i) + result->velocities.at(i + 1));
    max_error = std::max(max_error, (finite_difference - midpoint).cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_error, 1.0e-2);
}

// The same as the planar test above, with a floating joint that turns about a tilted axis while it
// translates.
TEST(FloatingToppraTest, LimitsAndReportsFloatingVelocitiesInTheBodyFrame) {
  const std::string urdf = R"(<robot name="base">
    <link name="world"/>
    <link name="base"/>
    <joint name="base_joint" type="floating">
      <parent link="world"/>
      <child link="base"/>
    </joint>
    <link name="arm"/>
    <joint name="arm_joint" type="revolute">
      <parent link="base"/>
      <child link="arm"/>
      <axis xyz="0 0 1"/>
      <limit lower="-3.14" upper="3.14" effort="1.0" velocity="0.5"/>
    </joint>
  </robot>)";
  auto scene = std::make_shared<Scene>("floating_scene", loadUrdfSceneDescriptionFromXml(urdf, {}));
  scene->importJointLimitsFromConfig(YAML::Load(R"(
    joint_limits:
      base_joint:
        max_velocity: [1.0, 0.2, 1.0, 1.0, 1.0, 1.0]
        max_acceleration: [0.5, 0.5, 0.5, 1.0, 1.0, 1.0]
      arm_joint:
        max_acceleration: [1.0])"));

  // Floating positions are (x, y, z, qx, qy, qz, qw), followed by the arm joint.
  const Eigen::Quaterniond rotation(
      Eigen::AngleAxisd(2.0, Eigen::Vector3d(1.0, 1.0, 1.0).normalized()));
  JointPath path;
  path.joint_names = {"base_joint", "arm_joint"};
  path.positions = {Eigen::Vector<double, 8>(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
                    Eigen::Vector<double, 8>(2.0, 0.0, 0.5, rotation.x(), rotation.y(),
                                             rotation.z(), rotation.w(), 1.0)};

  auto toppra = PathParameterizerTOPPRA(scene, "");
  const auto result = toppra.generate(path, {0.01, SplineFittingMode::Cubic});
  ASSERT_TRUE(result.has_value()) << result.error();
  EXPECT_NEAR(scene->configurationDistance(result->positions.back(), path.positions.back()), 0.0,
              1.0e-6);

  const Eigen::VectorXd vel_limit = scene->getVelocityLimitVectors("").value().second.cwiseAbs();
  const Eigen::VectorXd accel_limit =
      scene->getAccelerationLimitVectors("").value().second.cwiseAbs();
  EXPECT_LT(peakRatio(result->velocities, vel_limit), 1.02);
  EXPECT_LT(peakRatio(result->accelerations, accel_limit), 1.02);

  double max_velocity_error = 0.0;
  std::vector<double> acceleration_errors;
  for (size_t i = 0; i + 1 < result->times.size(); ++i) {
    const double dt = result->times.at(i + 1) - result->times.at(i);
    if (dt < 1.0e-6) {
      continue;
    }
    const Eigen::VectorXd finite_difference =
        scene->difference(result->positions.at(i), result->positions.at(i + 1)) / dt;
    const Eigen::VectorXd midpoint =
        0.5 * (result->velocities.at(i) + result->velocities.at(i + 1));
    max_velocity_error =
        std::max(max_velocity_error, (finite_difference - midpoint).cwiseAbs().maxCoeff());
    const Eigen::VectorXd acceleration =
        (result->velocities.at(i + 1) - result->velocities.at(i)) / dt;
    const Eigen::VectorXd acceleration_midpoint =
        0.5 * (result->accelerations.at(i) + result->accelerations.at(i + 1));
    acceleration_errors.push_back((acceleration - acceleration_midpoint).cwiseAbs().maxCoeff());
  }
  EXPECT_LT(max_velocity_error, 1.0e-2);

  // The acceleration jumps where the profile switches limits, so look past those few samples.
  std::sort(acceleration_errors.begin(), acceleration_errors.end());
  EXPECT_LT(acceleration_errors.at(acceleration_errors.size() * 9 / 10), 1.0e-2);
}

}  // namespace roboplan
