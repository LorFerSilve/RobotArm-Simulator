#pragma once

#include "robotics/kinematics/Joint3D.hpp"

#include <span>
#include <vector>

namespace robotics::kinematics {

// Returns the base pose and then the world pose of each child frame.
// Each child is parent * rotation(axis, angle) * linkAtZero. The joint
// rotates about the origin of its parent frame. The final pose is the tool
// frame, including any fixed offset and rotation on the last joint.
// Throws std::invalid_argument for an invalid axis or angle and
// std::overflow_error when a composed transform is not finite.
[[nodiscard]] std::vector<math::Transform3D> forwardKinematics3D(
    std::span<const Joint3D> joints, const math::Transform3D& base = {});

} // namespace robotics::kinematics
