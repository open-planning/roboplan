#include <algorithm>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>

#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene_context.hpp>

namespace roboplan {

std::vector<Eigen::Matrix4d> computeFramePath(const Scene& scene, const Eigen::VectorXd& q_start,
                                              const Eigen::VectorXd& q_end,
                                              const std::string& frame_name,
                                              const double max_step_size) {

  const auto distance = scene.configurationDistance(q_start, q_end);
  const auto num_steps = static_cast<size_t>(std::ceil(distance / max_step_size)) + 1;

  std::vector<Eigen::Matrix4d> frame_path;
  frame_path.reserve(num_steps);

  for (size_t idx = 0; idx <= num_steps; ++idx) {
    const auto fraction = static_cast<double>(idx) / static_cast<double>(num_steps);
    const auto q_interp = scene.interpolate(q_start, q_end, fraction);
    frame_path.push_back(scene.forwardKinematics(q_interp, frame_name));
  }

  return frame_path;
}

std::vector<Eigen::Matrix4d> computeFramePath(const Scene& scene,
                                              const std::vector<Eigen::VectorXd>& q_vec,
                                              const std::string& frame_name) {
  std::vector<Eigen::Matrix4d> frame_path;
  frame_path.reserve(q_vec.size());
  for (const auto& q : q_vec) {
    frame_path.push_back(scene.forwardKinematics(q, frame_name));
  }
  return frame_path;
}

std::vector<Eigen::VectorXd> resampleUniform(const std::vector<Eigen::VectorXd>& positions,
                                             size_t count, const Scene& scene,
                                             const Eigen::VectorXi& q_indices) {
  // Slack guarding the divide-by-span when a segment has effectively zero length.
  constexpr double kEps = 1e-9;

  const size_t n = positions.size();
  if (n <= 2 || count < 2) {
    return positions;
  }

  // configurationDistance / interpolate need full model configurations, but the input holds only
  // group coordinates. Write each waypoint into the group slice of two reusable full buffers,
  // seeded from the current state (non-group joints cancel in the distance and pass through).
  Eigen::VectorXd q_lhs = scene.getCurrentJointPositions();
  Eigen::VectorXd q_rhs = q_lhs;

  // Cumulative configuration-space arc length along the dense path.
  std::vector<double> cumulative(n, 0.0);
  q_lhs(q_indices) = positions.front();
  for (size_t i = 1; i < n; ++i) {
    q_rhs(q_indices) = positions.at(i);
    cumulative.at(i) = cumulative.at(i - 1) + scene.configurationDistance(q_lhs, q_rhs);
    q_lhs(q_indices) = positions.at(i);
  }
  const double total_length = cumulative.back();
  if (total_length <= 0.0) {
    return {positions.front(), positions.back()};
  }

  const size_t num_points = std::min(count, n);
  std::vector<Eigen::VectorXd> result;
  result.reserve(num_points);
  size_t segment = 0;
  for (size_t k = 0; k < num_points; ++k) {
    const double target =
        total_length * static_cast<double>(k) / static_cast<double>(num_points - 1);
    while (segment + 1 < n && cumulative.at(segment + 1) < target) {
      ++segment;
    }
    if (segment + 1 >= n) {
      result.push_back(positions.back());
      continue;
    }
    const double span = cumulative.at(segment + 1) - cumulative.at(segment);
    const double fraction = span > kEps ? (target - cumulative.at(segment)) / span : 0.0;
    q_lhs(q_indices) = positions.at(segment);
    q_rhs(q_indices) = positions.at(segment + 1);
    result.push_back(scene.interpolate(q_lhs, q_rhs, fraction)(q_indices).eval());
  }
  // Pin the exact endpoints.
  result.front() = positions.front();
  result.back() = positions.back();
  return result;
}

namespace {

/// @brief Shared traversal for the hasCollisionsAlongPath overloads.
/// @details Visits the same minimal set of configurations along the path and answers each collision
///   check via the `has_collisions` callable, so the public overloads only differ in which scratch
///   (a caller-owned SceneContext or the Scene's own) backs that check.
template <typename CollisionCheck>
bool hasCollisionsAlongPathImpl(const Scene& scene, const CollisionCheck& has_collisions,
                                const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end,
                                const double max_step_size, const bool bisection,
                                const bool check_endpoints) {
  const auto distance = scene.configurationDistance(q_start, q_end);

  // Skipped when the caller has already validated both endpoints.
  const bool collision_at_endpoints =
      check_endpoints && (has_collisions(q_start) || has_collisions(q_end));

  // Special case for short paths (also handles division by zero in the next case).
  if (distance <= max_step_size) {
    return collision_at_endpoints;
  }

  // In the general case, check the first and last points, then all the intermediate ones.
  if (collision_at_endpoints) {
    return true;
  }

  const auto num_steps = static_cast<size_t>(std::ceil(distance / max_step_size));

  if (bisection) {
    // Visit the interior grid points {1, ..., num_steps - 1} coarse-to-fine by recursively
    // bisecting intervals: the same points as the linear scan, but collisions near the middle of
    // an edge are found first.
    std::queue<std::pair<size_t, size_t>> intervals;
    intervals.emplace(0, num_steps);
    while (!intervals.empty()) {
      const auto [low, high] = intervals.front();
      intervals.pop();
      const size_t mid = low + (high - low) / 2;
      if (mid == low) {
        continue;  // No interior grid point in this interval.
      }
      const auto fraction = static_cast<double>(mid) / static_cast<double>(num_steps);
      if (has_collisions(scene.interpolate(q_start, q_end, fraction))) {
        return true;
      }
      intervals.emplace(low, mid);
      intervals.emplace(mid, high);
    }
    return false;
  }

  for (size_t idx = 1; idx < num_steps; ++idx) {
    const auto fraction = static_cast<double>(idx) / static_cast<double>(num_steps);
    if (has_collisions(scene.interpolate(q_start, q_end, fraction))) {
      return true;
    }
  }
  return false;
}

}  // namespace

bool hasCollisionsAlongPath(const Scene& scene, const SceneContext& scene_context,
                            const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end,
                            const double max_step_size, const bool bisection,
                            const bool check_endpoints) {
  return hasCollisionsAlongPathImpl(
      scene, [&](const Eigen::VectorXd& q) { return scene_context.hasCollisions(q); }, q_start,
      q_end, max_step_size, bisection, check_endpoints);
}

bool hasCollisionsAlongPath(const Scene& scene, const Eigen::VectorXd& q_start,
                            const Eigen::VectorXd& q_end, const double max_step_size,
                            const bool bisection, const bool check_endpoints) {
  return hasCollisionsAlongPathImpl(
      scene, [&](const Eigen::VectorXd& q) { return scene.hasCollisions(q); }, q_start, q_end,
      max_step_size, bisection, check_endpoints);
}

tl::expected<double, std::string>
computePathLength(const Scene& scene, const std::string& group_name, const JointPath& path) {
  if (path.positions.size() < 2) {
    return tl::make_unexpected("Path must contain 2 or more points!");
  }

  double length = 0.0;
  for (size_t idx = 0; idx + 1 < path.positions.size(); ++idx) {
    const auto q_start = scene.toFullJointPositions(group_name, path.positions[idx]);
    const auto q_end = scene.toFullJointPositions(group_name, path.positions[idx + 1]);
    length += scene.configurationDistance(q_start, q_end);
  }
  return length;
}

PathShortcutter::PathShortcutter(const std::shared_ptr<Scene> scene,
                                 const PathShortcuttingOptions& options)
    : scene_{scene}, options_{options} {

  // Validate the joint group.
  const auto maybe_joint_group_info = scene_->getJointGroupInfo(options_.group_name);
  if (!maybe_joint_group_info) {
    throw std::runtime_error("Could not initialize path shortcutter: " +
                             maybe_joint_group_info.error());
  }
  joint_group_info_ = maybe_joint_group_info.value();
}

tl::expected<JointPath, std::string>
PathShortcutter::shortcut(const JointPath& path,
                          const std::vector<std::shared_ptr<Constraint>>& constraints,
                          const std::optional<Eigen::VectorXd>& q_reference) const {
  if (q_reference) {
    if (const auto valid = scene_->validateReferencePositions(*q_reference); !valid) {
      return tl::make_unexpected("PathShortcutter::shortcut: " + valid.error());
    }
  }

  const double max_step_size = options_.max_step_size;
  const unsigned int max_convergence_iters = options_.max_convergence_iters;

  // Make a copy of the provided path's configurations.
  JointPath shortened_path = path;
  auto& path_configs = shortened_path.positions;

  // We sample in the range (0, 1] of the path length to prevent modification of the starting
  // configuration.
  std::random_device rd;
  std::mt19937 gen(options_.seed < 0 ? rd() : static_cast<unsigned int>(options_.seed));
  std::uniform_real_distribution<double> dis(std::numeric_limits<double>::epsilon(), 1.0);

  // Snapshot the scene into a private context for this shortcutting pass, so all connection checks
  // below use their own scratch instead of the Scene's shared collision data.
  SceneContext scene_context(*scene_);
  if (q_reference) {
    scene_context.setJointPositions(*q_reference);
  }
  // The full joint positions supplying the joints outside the group.
  const Eigen::VectorXd& q_base = scene_context.getJointPositions();

  std::optional<ConstraintProjector> projector;
  if (!constraints.empty()) {
    projector.emplace(scene_, options_.group_name, constraints, options_.constraint_projection);
  }

  auto q_start = q_base;
  auto q_end = q_base;

  // Count of consecutive iterations that failed to apply a shortcut. Once this reaches
  // `max_convergence_iters` the path is considered converged and we stop early.
  unsigned int empty_iters = 0;

  const auto& q_indices = joint_group_info_.q_indices;
  for (unsigned int i = 0; i < options_.max_iters; ++i) {
    if (path_configs.size() < 3) {
      // The path is at maximum shortcutted-ness
      break;
    }

    // Periodically collapse redundant vertices left behind by corner-cutting shortcuts, so the
    // working path stays compact rather than accumulating unhelpful micro-segments.
    if (i > 0 && i % options_.redundant_removal_iters == 0) {
      removeRedundantVertices(path_configs, q_base, scene_context, projector);
      if (path_configs.size() < 3) {
        break;
      }
    }

    // Recompute the path lengths every iteration. If we can't compute these we can
    // assume we are done (the path is at maximum shortness).
    const auto path_lengths_maybe = pathLengths(shortened_path, q_base);
    if (!path_lengths_maybe.has_value()) {
      break;
    }
    const auto& path_lengths = path_lengths_maybe.value();
    const double path_length = path_lengths(path_lengths.size() - 1);

    // Randomly sample two points along the path.
    double low = dis(gen) * path_length;
    double high = dis(gen) * path_length;
    if (low > high) {
      std::swap(low, high);
    }
    auto [q_low, idx_low] = configurationAtPathLength(shortened_path, path_lengths, low, q_base);
    auto [q_high, idx_high] = configurationAtPathLength(shortened_path, path_lengths, high, q_base);

    // Samples are on the same segment so shortening would have no effect.
    if (idx_high == idx_low) {
      if (max_convergence_iters > 0 && ++empty_iters >= max_convergence_iters) {
        break;
      }
      continue;
    }

    // We generally want the new path to be:
    //
    // q_start - > q_low -> q_high -> q_end
    //
    // Because q_low and q_high exist on valid segments, we do not need to check the preceding
    // and following connections. We ONLY need to ensure that q_low and q_high are directly
    // connectable!
    //
    // If `q_start` and `q_low` (or `q_high` and `q_end`) are closer than max_step_size, use the
    // existing configuration as the sample instead of adding a new one.
    q_start(q_indices) = path_configs[idx_low - 1];
    if (scene_->configurationDistance(q_start, q_low) < max_step_size) {
      q_low = q_start;
      low = path_lengths(idx_low - 1);
      idx_low--;  // Remove the existing configuration
    }

    q_end(q_indices) = path_configs[idx_high];
    if (scene_->configurationDistance(q_high, q_end) < max_step_size) {
      q_high = q_end;
      high = path_lengths(idx_high);
      idx_high++;  // Remove the existing configuration
    }

    // Ensure the new connection is valid. If not, try again.
    // Constraint checks are cheaper than collision checks, so they run first.
    std::vector<Eigen::VectorXd> shortcut_configs = {q_low(q_indices), q_high(q_indices)};
    bool connected = true;
    if (projector.has_value() && (!projector->satisfies(q_low) || !projector->satisfies(q_high))) {
      // Interpolated samples can fall slightly off the constraints between the checked points of
      // an edge, and a shortcut can only start and end on them.
      connected = false;
    } else if (!projector.has_value() || projector->satisfiesAlongPath(q_low, q_high, max_step_size,
                                                                       /*check_endpoints*/ false)) {
      connected = !hasCollisionsAlongPath(*scene_, scene_context, q_low, q_high, max_step_size);
    } else {
      // A straight shortcut is never longer than the section it replaces, but a projected one can
      // be, so bound the walk by that section's length.
      const double section_length = high - low;

      // Skip sections that are already nearly straight, which a walk is unlikely to beat.
      std::optional<std::vector<Eigen::VectorXd>> maybe_configs;
      if (section_length >
          options_.constrained_min_detour_ratio * scene_->configurationDistance(q_low, q_high)) {
        maybe_configs =
            constrainedConnect(q_low, q_high, section_length, scene_context, *projector);
      }
      connected = maybe_configs.has_value();
      if (connected) {
        shortcut_configs.pop_back();
        shortcut_configs.insert(shortcut_configs.end(), maybe_configs->begin(),
                                maybe_configs->end());
      }
    }
    if (!connected) {
      if (max_convergence_iters > 0 && ++empty_iters >= max_convergence_iters) {
        break;
      }
      continue;
    }

    // Replace elements from idx_low to idx_high (exclusive) with the shortcut.
    path_configs.erase(path_configs.begin() + idx_low, path_configs.begin() + idx_high);
    path_configs.insert(path_configs.begin() + idx_low, shortcut_configs.begin(),
                        shortcut_configs.end());

    // A shortcut was applied, so the path made progress; reset the convergence counter.
    empty_iters = 0;
  }

  // Final cleanup pass to collapse any redundant vertices remaining at convergence.
  removeRedundantVertices(path_configs, q_base, scene_context, projector);

  return shortened_path;
}

size_t PathShortcutter::removeRedundantVertices(
    std::vector<Eigen::VectorXd>& path_configs, const Eigen::VectorXd& q_base,
    const SceneContext& scene_context, std::optional<ConstraintProjector>& projector) const {
  const auto& q_indices = joint_group_info_.q_indices;
  auto q_prev = q_base;
  auto q_next = q_base;

  size_t total_removed = 0;
  bool removed_any = true;
  while (removed_any) {
    removed_any = false;
    // Walk the interior vertices, deleting any whose neighbors connect directly. When a vertex is
    // removed we do not advance, so the new adjacency (i-1, i+1) is re-evaluated immediately.
    size_t i = 1;
    while (i + 1 < path_configs.size()) {
      q_prev(q_indices) = path_configs[i - 1];
      q_next(q_indices) = path_configs[i + 1];
      // The neighbors are existing valid path nodes, so skip the endpoint checks. The cheaper
      // constraint check runs first.
      if ((!projector.has_value() ||
           projector->satisfiesAlongPath(q_prev, q_next, options_.max_step_size,
                                         /* check_endpoints */ false)) &&
          !hasCollisionsAlongPath(*scene_, scene_context, q_prev, q_next, options_.max_step_size,
                                  /* bisection */ false, /* check_endpoints */ false)) {
        path_configs.erase(path_configs.begin() + i);
        ++total_removed;
        removed_any = true;
      } else {
        ++i;
      }
    }
  }

  return total_removed;
}

std::optional<std::vector<Eigen::VectorXd>>
PathShortcutter::constrainedConnect(const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end,
                                    double max_length, const SceneContext& scene_context,
                                    ConstraintProjector& projector) const {
  // Mirrors the constrained extension in RRT::growTree.
  const auto& q_indices = joint_group_info_.q_indices;
  const double step_size = options_.constraint_projection.path_step_size;

  std::vector<Eigen::VectorXd> configs;
  Eigen::VectorXd q_current = q_start;
  double distance_to_end = scene_->configurationDistance(q_current, q_end);
  double length = 0.0;
  while (distance_to_end > 0.0) {
    // The last step lands exactly on `q_end`, which already satisfies the constraints.
    Eigen::VectorXd q_next = q_end;
    if (distance_to_end > step_size) {
      q_next = scene_->interpolate(q_current, q_end, step_size / distance_to_end);
      if (!projector.project(q_next)) {
        return std::nullopt;
      }
    }

    const double step_distance = scene_->configurationDistance(q_current, q_next);
    const double distance_from_end = scene_->configurationDistance(q_next, q_end);
    length += step_distance;
    if (distance_from_end >= distance_to_end || step_distance > 2.0 * step_size ||
        length + distance_from_end >= max_length || !scene_->isValidConfiguration(q_next) ||
        hasCollisionsAlongPath(*scene_, scene_context, q_current, q_next, options_.max_step_size) ||
        !projector.satisfiesAlongPath(q_current, q_next, options_.max_step_size,
                                      /*check_endpoints*/ false)) {
      return std::nullopt;
    }

    configs.push_back(q_next(q_indices));
    q_current = q_next;
    distance_to_end = distance_from_end;
  }
  return configs;
}

tl::expected<Eigen::VectorXd, std::string>
PathShortcutter::getPathLengths(const JointPath& path) const {
  // The joints outside the group are equal at both ends of every segment, so they add nothing to
  // the length and any base configuration gives the same result.
  return pathLengths(path, scene_->getCurrentJointPositions());
}

std::pair<Eigen::VectorXd, size_t> PathShortcutter::getConfigurationAtPathLength(
    const JointPath& path, const Eigen::VectorXd& path_lengths, double length) const {
  return configurationAtPathLength(path, path_lengths, length, scene_->getCurrentJointPositions());
}

tl::expected<Eigen::VectorXd, std::string>
PathShortcutter::pathLengths(const JointPath& path, const Eigen::VectorXd& q_base) const {
  if (path.positions.size() < 2) {
    return tl::make_unexpected("Path must contain 2 or more points!");
  }

  Eigen::VectorXd path_length_list;
  path_length_list.resize(path.positions.size());
  auto q_start = q_base;
  auto q_end = q_base;

  // Iteratively compute path lengths from start to finish
  double path_length = 0.0;
  path_length_list(0) = path_length;
  for (size_t idx = 0; idx < path.positions.size() - 1; ++idx) {
    q_start(joint_group_info_.q_indices) = path.positions[idx];
    q_end(joint_group_info_.q_indices) = path.positions[idx + 1];
    path_length += scene_->configurationDistance(q_start, q_end);
    path_length_list(idx + 1) = path_length;
  }

  return path_length_list;
}

std::pair<Eigen::VectorXd, size_t>
PathShortcutter::configurationAtPathLength(const JointPath& path,
                                           const Eigen::VectorXd& path_lengths, double length,
                                           const Eigen::VectorXd& q_base) const {
  auto q_start = q_base;
  auto q_end = q_base;
  for (long idx = 1; idx < path_lengths.size() - 1; ++idx) {
    // Find the first waypoint whose cumulative length is >= length.
    if (length > path_lengths(idx)) {
      continue;
    }

    // Interpolate to the joint configuration
    const double delta_scale =
        (length - path_lengths(idx - 1)) / (path_lengths(idx) - path_lengths(idx - 1));
    q_start(joint_group_info_.q_indices) = path.positions[idx - 1];
    q_end(joint_group_info_.q_indices) = path.positions[idx];
    const Eigen::VectorXd q_interp = scene_->interpolate(q_start, q_end, delta_scale);

    return {q_interp, idx};
  }

  // If we get here then the index is the end of the list and we should just return the goal pose.
  q_end(joint_group_info_.q_indices) = path.positions.back();
  return {q_end, path.positions.size() - 1};
}

}  // namespace roboplan
