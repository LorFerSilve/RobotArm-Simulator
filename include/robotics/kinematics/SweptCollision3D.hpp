#pragma once

#include "robotics/geometry/Obstacles3D.hpp"
#include "robotics/kinematics/Joint3D.hpp"

#include <optional>
#include <span>
#include <stop_token>
#include <vector>

namespace robotics::kinematics {

struct CollisionScene3D {
    std::vector<geometry::Obstacle3D> obstacles;
    std::vector<double> linkRadii; // Metres, base to tool. Empty uses centrelines.
    double selfClearance{};       // Additional gap between nonadjacent capsules.
    double obstacleClearance{};   // Additional gap between capsules and obstacles.
    std::optional<double> floorHeight{}; // World Z floor for links beyond the mounted base (link 0).
};

// Links are capsules between consecutive FK frame origins. Self-collision
// checks omit neighbours, including neighbours joined through zero-offset
// wrist joints. Contact counts as collision.
[[nodiscard]] bool armClear3D(
    std::span<const Joint3D> joints, const CollisionScene3D& scene = {},
    const math::Transform3D& base = {});

// Certifies an entire linear interpolation of joint angles, including its
// endpoints. Returns false on contact, cancellation, or insufficient
// clearance to certify within the subdivision budget.
// Invalid geometry or angle counts throw std::invalid_argument. A
// non-representable FK pose or motion bound throws std::overflow_error.
[[nodiscard]] bool sweptArmClear3D(
    std::span<const Joint3D> joints, std::span<const double> from, std::span<const double> to,
    const CollisionScene3D& scene = {}, const math::Transform3D& base = {},
    std::stop_token cancellation = {});

} // namespace robotics::kinematics
