#pragma once

#include "robotics/kinematics/PathPlanning2D.hpp"

#include <filesystem>
#include <stop_token>
#include <vector>

namespace robotics::kinematics {

// An owned snapshot of one planner request in world coordinates and radians.
struct PlanningScenario2D {
    std::vector<Joint2D> joints;
    std::vector<JointLimits2D> limits;
    math::Vec2 target{};
    MotionSettings2D settings{};
    std::vector<geometry::Obstacle2D> obstacles;
};

[[nodiscard]] PlannedJointPath2D planJointPath2D(
    const PlanningScenario2D& scenario, std::stop_token cancellation = {});

// Save and load the versioned planning-input format. The codec checks the
// file structure and finite values. The planner checks physical validity
// when run so rejected starts and goals can also be reproduced.
void savePlanningScenario2D(const std::filesystem::path& path, const PlanningScenario2D& scenario);
[[nodiscard]] PlanningScenario2D loadPlanningScenario2D(const std::filesystem::path& path);

} // namespace robotics::kinematics
