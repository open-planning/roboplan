#pragma once

#include <optional>
#include <string>
#include <vector>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/types.hpp>
#include <tl/expected.hpp>
#include <toppra/algorithm/toppra.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>

namespace roboplan {

/// @brief Enumeration for TOPP-RA spline fitting mode.
/// @details Refer to the TOPPRAOptions::mode documentation for more information.
enum class SplineFittingMode {
  Hermite,
  Cubic,
  Adaptive,
  LinearBlend,
};

/// @brief Options controlling TOPP-RA time parameterization.
struct TOPPRAOptions {
  /// @brief The sample time of the output trajectory, in seconds. Must be strictly positive.
  double dt = 0.01;

  /// @brief The mode to use for spline fitting the path. Options include:
  ///
  ///   - `SplineFittingMode::Hermite`: Fits a cubic Hermite spline with zero velocity at all
  ///   waypoints. This can cause slow execution, but guarantees perfect adherence to the path.
  ///   - `SplineFittingMode::Cubic`: Fits a cubic spline with zero acceleration only at the
  ///     endpoints. This is smoother, but can deviate from the desired path, so it is collision
  ///     checked and falls back to Hermite mode if a collision is found.
  ///   - `SplineFittingMode::Adaptive`: Uses the cubic mode but iteratively collision checks
  ///     and adds intermediate points if it finds collisions, up to a maximum number of iterations.
  ///     If the path is not collision-free after the maximum iterations, falls back to Hermite
  ///     mode. Refer to Section 3.5 of https://groups.csail.mit.edu/rrg/papers/Richter_ISRR13.pdf
  ///     for more details on this approach.
  ///   - `SplineFittingMode::LinearBlend`: Represents the path as straight-line segments joined
  ///     by circular corner blends (see LinearBlendPath). Unlike the spline modes, densely sampled
  ///     or slightly noisy waypoints do not slow the trajectory. Corners are rounded within
  ///     `max_blend_deviation`, and the blended path is collision checked, falling back to
  ///     Hermite mode if a collision is found.
  SplineFittingMode mode = SplineFittingMode::Hermite;

  /// @brief A scaling factor in (0, 1] for velocity limits.
  double velocity_scale = 1.0;

  /// @brief A scaling factor in (0, 1] for acceleration limits.
  double acceleration_scale = 1.0;

  /// @brief Maximum number of adaptive iterations, if adaptive mode is enabled.
  int max_adaptive_iterations = 10;

  /// @brief If adaptive mode is enabled, this is the maximum joint configuration step size to
  /// sample generated splines for collision checking.
  double max_adaptive_step_size = 0.05;

  /// @brief Maximum distance a corner blend may deviate from the sharp corner, in the joint
  /// configuration's units. Only used by `SplineFittingMode::LinearBlend`. Larger values round
  /// corners more (faster, but the path strays further from the waypoints); values <= 0 disable
  /// blending (a pure polyline that stops at each corner).
  double max_blend_deviation = 0.01;
};

/// @brief Trajectory time parameterizer using the TOPP-RA algorithm.
/// @details This directly uses https://github.com/hungpham2511/toppra.
class PathParameterizerTOPPRA {
public:
  /// @brief Constructor.
  /// @param scene A pointer to the scene to use for path parameterization.
  /// @param group_name The name of the joint group to use.
  PathParameterizerTOPPRA(const std::shared_ptr<Scene> scene, const std::string& group_name = "");

  /// @brief Time-parameterizes a joint-space path using TOPP-RA.
  /// @details Planar joint velocities and accelerations are limited and reported in the joint's
  /// body frame.
  /// @param path The path to time parameterize.
  /// @param options Options controlling the time parameterization. Refer to TOPPRAOptions.
  /// @param q_reference The full joint positions of the joints outside the group, used to
  /// collision check the fitted path (all modes but Hermite). If nullopt, the current joint
  /// positions are used.
  /// @param start_velocity The group's joint velocities at the first waypoint, for replanning
  /// while moving. If set, the path is a cubic spline that leaves the first waypoint along it,
  /// whatever the mode, and generation fails if that spline collides or cannot be followed
  /// within the limits. It can be followed when the path first continues along the velocity for
  /// about twice the stopping distance, with waypoints about that far apart.
  /// @return The trajectory if successful, else a string describing the error.
  tl::expected<JointTrajectory, std::string>
  generate(const JointPath& path, const TOPPRAOptions& options = {},
           const std::optional<Eigen::VectorXd>& q_reference = std::nullopt,
           const std::optional<Eigen::VectorXd>& start_velocity = std::nullopt);

private:
  /// @brief Helper function to convert the raw joint path to TOPP-RA compatible position vectors.
  /// @param path The joint path to convert.
  /// @param q_base The full joint positions supplying the joints outside the group, used to
  /// interpolate planar joints.
  /// @return The TOPP-RA compatible vectors of collapsed joint paths if successful, else a string
  /// describing the error.
  tl::expected<toppra::Vectors, std::string> getPathPositionVectors(const JointPath& path,
                                                                    const Eigen::VectorXd& q_base);

  /// @brief Helper function to extract a natural cubic spline from a joint path.
  /// @details This defines zero velocity and acceleration at the endpoints only, meaning that
  /// intermediate waypoints are passed through smoothly, but could deviate from the original path
  /// and therefore lead to collisions.
  /// @param path_pos_vecs The joint path position vectors.
  /// @param start_tangent If set, the path derivative at the first waypoint.
  /// @return The resulting cubic spline.
  std::shared_ptr<toppra::PiecewisePolyPath>
  generateCubicSpline(const toppra::Vectors& path_pos_vecs,
                      const std::optional<Eigen::VectorXd>& start_tangent = std::nullopt);

  /// @brief Helper function to extract a cubic Hermite spline from a joint path.
  /// @details This enforces zero velocity and acceleration at all waypoints, meaning the desired
  /// path is exactly adhered to. If the path was checked for collisions, this spline is also safe.
  /// @param path_pos_vecs The joint path position vectors.
  /// @return The resulting cubic Hermite spline.
  std::shared_ptr<toppra::PiecewisePolyPath>
  generateCubicHermiteSpline(const toppra::Vectors& path_pos_vecs);

  /// @brief A pointer to the scene.
  std::shared_ptr<Scene> scene_;

  /// @brief The name of the joint group.
  std::string group_name_;

  /// @brief The names of the joints in the group.
  std::vector<std::string> joint_names_;

  /// @brief The stored velocity lower limits.
  toppra::Vector vel_lower_limits_;

  /// @brief The stored velocity upper limits.
  toppra::Vector vel_upper_limits_;

  /// @brief The stored acceleration lower limits.
  toppra::Vector acc_lower_limits_;

  /// @brief The stored acceleration upper limits.
  toppra::Vector acc_upper_limits_;

  /// @brief Position indices of the joint group within the full model configuration.
  Eigen::VectorXi q_indices_;

  /// @brief A list of position indices with continuous degrees of freedom.
  /// @details This is used to figure out which joints need to be wrapped.
  std::vector<size_t> continuous_q_indices_;

  /// @brief The collapsed position index of each planar joint's x coordinate.
  /// @details If any, edges between path waypoints are densely resampled using the scene's
  /// SE(2)-aware interpolation so the spline knots track the actual Lie-group motion of the
  /// planar joint(s), and their velocities are limited and reported in their body frames.
  std::vector<size_t> planar_q_indices_;
};

}  // namespace roboplan
