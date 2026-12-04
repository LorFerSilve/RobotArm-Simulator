#pragma once

#include "robotics/kinematics/PathPlanning2D.hpp"

namespace robotics::kinematics {

struct MovingObstacleStep2D {
    MotionStatus2D motion;
    bool advanceTime{};
};

// Advance one simulation tick only if a checked continuation or stop is available.
// Advance the obstacle clock by dt only when advanceTime is true. At a controlled
// stop, install a plan from rest using the obstacle's remainingEnvelope().
[[nodiscard]] MovingObstacleStep2D advanceWithMovingObstacle2D(
    PlannedMotion2D& motion, std::span<Joint2D> joints, std::span<const JointLimits2D> limits,
    const geometry::LinearMovingCircle2D& obstacle, double time, double dt,
    const MotionSettings2D& settings = {}, std::span<const geometry::Obstacle2D> obstacles = {});

} // namespace robotics::kinematics
