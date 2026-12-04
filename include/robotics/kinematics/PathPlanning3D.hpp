#pragma once

#include "robotics/kinematics/InverseKinematics3D.hpp"
#include "robotics/kinematics/SweptCollision3D.hpp"

#include <cstddef>
#include <span>
#include <stop_token>
#include <vector>

namespace robotics::kinematics {

struct PlanningSettings3D {
    IKSettings3D ik{};
    std::size_t maxIkAttempts{24};
    std::size_t maxRrtIterations{1800}; // Zero uses direct edges only.
};

enum class PlanningFailure3D {
    None,
    Cancelled,
    StartOutOfLimits,
    GoalOutOfLimits,
    StartInCollision,
    GoalInCollision,
    IKSearchExhausted,
    PathSearchExhausted,
    PositionOutOfReach
};

struct PlannedJointPath3D {
    // Radians, including the start and goal. Consecutive waypoints use
    // linear joint-space interpolation. A failure returns no waypoints.
    std::vector<std::vector<double>> waypoints;
    PlanningFailure3D failure{PlanningFailure3D::None};
    double terminalPositionError{};    // Metres, for a Cartesian goal.
    double terminalOrientationError{}; // Radians, for a pose goal.

    [[nodiscard]] bool found() const noexcept { return !waypoints.empty(); }
};

// Joint limits are inclusive. Equal limits lock a joint in place.
// The planner checks endpoints, then tries a direct edge and RRT-Connect.
// Invalid input throws std::invalid_argument. A non-representable numerical
// result throws std::overflow_error.
[[nodiscard]] PlannedJointPath3D planJointPath3D(
    std::span<const Joint3D> joints, std::span<const JointLimits3D> limits,
    std::span<const double> goal, const CollisionScene3D& scene = {},
    const PlanningSettings3D& settings = {}, const math::Transform3D& base = {},
    std::stop_token cancellation = {});

// World-space goals use bounded IK attempts and then the same joint-space
// planner. Failures report the outcome of the configured search budget.
[[nodiscard]] PlannedJointPath3D planPositionPath3D(
    std::span<const Joint3D> joints, std::span<const JointLimits3D> limits,
    math::Vec3 goal, const CollisionScene3D& scene = {},
    const PlanningSettings3D& settings = {}, const math::Transform3D& base = {},
    std::stop_token cancellation = {});

[[nodiscard]] PlannedJointPath3D planPosePath3D(
    std::span<const Joint3D> joints, std::span<const JointLimits3D> limits,
    const math::Transform3D& goal, const CollisionScene3D& scene = {},
    const PlanningSettings3D& settings = {}, const math::Transform3D& base = {},
    std::stop_token cancellation = {});

} // namespace robotics::kinematics
