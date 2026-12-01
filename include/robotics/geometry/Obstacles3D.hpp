#pragma once

#include "robotics/math/Vec3.hpp"

#include <variant>

namespace robotics::geometry {

// Static world-space shapes in metres.
struct Sphere3D {
    math::Vec3 center{};
    double radius{};
};

struct Box3D {
    math::Vec3 center{};
    math::Vec3 halfExtents{};
};

using Obstacle3D = std::variant<Sphere3D, Box3D>;

[[nodiscard]] bool validObstacle3D(const Obstacle3D& obstacle) noexcept;

// A segment expanded by an isotropic clearance is a capsule. Contact and
// numerically ambiguous separations count as collision. Invalid geometry
// or clearance throws std::invalid_argument.
[[nodiscard]] bool segmentHitsObstacle3D(math::Vec3 from, math::Vec3 to,
                                       const Obstacle3D& obstacle, double clearance = 0.0);

} // namespace robotics::geometry
