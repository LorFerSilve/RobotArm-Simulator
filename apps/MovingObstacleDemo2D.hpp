#pragma once

#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/PlanningScenario2D.hpp"

#include <array>
#include <span>

namespace robotarm::demo {

struct MovingObstacleDemo2D {
    std::array<robotics::kinematics::Joint2D, 2> start{{
        {1.7, -0.33, 0.0, 0.055}, {1.05, -1.05, 0.0, 0.045}
    }};
    std::array<robotics::kinematics::JointLimits2D, 2> limits{{
        {-0.48, 0.55, 0.9, 6.0}, {-1.08, -1.02, 1.7, 6.0}
    }};
    robotics::kinematics::MotionSettings2D settings{.obstacleClearance = 0.07};
    robotics::geometry::LinearMovingCircle2D obstacle{{{2.34, -2.4}, 0.20}, {2.34, 2.6}, 3.25};

    [[nodiscard]] robotics::math::Vec2 target() const {
        auto goal = start;
        goal.front().angle = 0.44;
        return robotics::kinematics::forwardKinematics(goal).back();
    }

    [[nodiscard]] robotics::kinematics::PlanningScenario2D planningScenario(
        std::span<const robotics::kinematics::Joint2D> pose, double time, bool initial) const {
        auto obstacleForPlan = initial ? robotics::geometry::Obstacle2D{obstacle.at(time)} :
                                         obstacle.remainingEnvelope(time);
        return {{pose.begin(), pose.end()}, {limits.begin(), limits.end()}, target(), settings,
                {obstacleForPlan}};
    }
};

} // namespace robotarm::demo
