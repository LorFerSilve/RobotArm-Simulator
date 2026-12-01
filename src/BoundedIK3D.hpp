#pragma once

#include "robotics/kinematics/InverseKinematics3D.hpp"

#include <stop_token>

namespace robotics::kinematics::detail {

// The planner supplies validated limits and a seed inside them.
IKResult3D solveIK3D(std::span<const Joint3D> joints, math::Vec3 target,
                     const math::Transform3D* orientation, const IKSettings3D& settings,
                     const math::Transform3D& base, std::span<const JointLimits3D> limits,
                     std::stop_token cancellation);

} // namespace robotics::kinematics::detail
