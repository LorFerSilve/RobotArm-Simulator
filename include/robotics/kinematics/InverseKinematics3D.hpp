#pragma once

#include "robotics/kinematics/Joint3D.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace robotics::kinematics {

struct IKSettings3D {
    double positionTolerance{0.005};   // Metres.
    double orientationTolerance{0.01}; // Radians.
    double orientationWeight{1.0};     // Metres per radian in the pose solve.
    double damping{0.05};               // Damped least-squares regularization.
    double maxJointStep{0.25};           // Radians per iteration.
    std::size_t maxIterations{150};
};

enum class IKStatus3D { Reached, Stalled, IterationLimit };

struct IKResult3D {
    std::vector<double> angles; // Radians, in joint order.
    double positionError{};     // Metres.
    double orientationError{};  // Radians. Zero for a position-only solve.
    std::size_t iterations{};   // Number of attempted joint updates.
    IKStatus3D status{IKStatus3D::Stalled};

    [[nodiscard]] bool reached() const noexcept { return status == IKStatus3D::Reached; }
};

// Solve locally from the supplied joint angles. Input joints stay read-only.
// The result contains the last accepted angles and their remaining error.
// Throws std::invalid_argument for malformed input and std::overflow_error
// if the numerical solve exceeds the representable range.
[[nodiscard]] IKResult3D solvePositionIK3D(
    std::span<const Joint3D> joints, math::Vec3 target,
    const IKSettings3D& settings = {}, const math::Transform3D& base = {});

// A world-frame target pose, with both position and orientation tolerances.
[[nodiscard]] IKResult3D solvePoseIK3D(
    std::span<const Joint3D> joints, const math::Transform3D& target,
    const IKSettings3D& settings = {}, const math::Transform3D& base = {});

} // namespace robotics::kinematics
