#pragma once

#include "robotics/kinematics/Joint3D.hpp"

#include <span>
#include <vector>

namespace robotics::kinematics {

struct JacobianColumn3D {
    math::Vec3 linear{};  // Tool-point velocity in metres per radian.
    math::Vec3 angular{}; // Tool angular velocity in radians per radian.
};

// Returns the 6 x N geometric Jacobian at the tool, expressed in world axes.
// Pass the N + 1 frames from forwardKinematics3D for the same configuration.
// Throws std::invalid_argument for mismatched frames or invalid axes and
// std::overflow_error if a column cannot be represented.
[[nodiscard]] std::vector<JacobianColumn3D> endEffectorJacobian3D(
    std::span<const Joint3D> joints, std::span<const math::Transform3D> frames);

} // namespace robotics::kinematics
