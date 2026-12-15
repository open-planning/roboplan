#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <roboplan/core/scene.hpp>

namespace roboplan::detail {

// Use the link for robot geometry. Added objects, MJCF world geometry (frame zero)
// and joint-only geometry (no parent frame) keep their own names.
inline const std::string& collisionBodyName(const Scene& scene, pinocchio::GeomIndex index) {
  const auto& geometry = scene.getCollisionModel().geometryObjects.at(index);
  if (index < scene.getRobotCollisionGeometryIds().size() && geometry.parentFrame != 0 &&
      geometry.parentFrame < scene.getModel().frames.size()) {
    return scene.getModel().frames.at(geometry.parentFrame).name;
  }
  return geometry.name;
}

// Resolve names before touching any requests. A link may have several collision geometries.
inline tl::expected<std::vector<std::optional<double>>, std::string>
resolveCollisionMargins(const Scene& scene, double default_margin,
                        const std::map<std::string, double>& overrides) {
  if (!std::isfinite(default_margin) || default_margin < 0.0) {
    return tl::make_unexpected("The default collision margin must be finite and nonnegative.");
  }
  std::vector<std::optional<double>> margins(scene.getCollisionModel().ngeoms);
  for (const auto& [body, margin] : overrides) {
    if (!std::isfinite(margin) || margin < 0.0) {
      return tl::make_unexpected("Collision margin for '" + body +
                                 "' must be finite and nonnegative.");
    }
    bool found = false;
    for (pinocchio::GeomIndex i = 0; i < margins.size(); ++i) {
      if (collisionBodyName(scene, i) == body) {
        margins[i] = margin;
        found = true;
      }
    }
    if (!found) {
      return tl::make_unexpected("No collision geometry found for '" + body + "'.");
    }
  }
  return margins;
}

inline void applyCollisionMargins(const pinocchio::GeometryModel& model,
                                  pinocchio::GeometryData& data, double default_margin,
                                  const std::vector<std::optional<double>>& margins) {
  for (std::size_t k = 0; k < model.collisionPairs.size(); ++k) {
    const auto& pair = model.collisionPairs[k];
    data.collisionRequests[k].security_margin =
        std::max(margins[pair.first], margins[pair.second]).value_or(default_margin);
  }
}

}  // namespace roboplan::detail
