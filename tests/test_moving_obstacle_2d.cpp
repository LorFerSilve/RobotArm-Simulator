#include "MovingObstacleDemo2D.hpp"

#include "robotics/kinematics/MovingObstacleMotion2D.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

using namespace robotics::kinematics;
using robotics::geometry::LinearMovingCircle2D;
using robotics::geometry::Obstacle2D;
using robotics::geometry::hasObstacleCollision;
using robotarm::demo::MovingObstacleDemo2D;

constexpr double dt = 1.0 / 60.0;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkBetweenTicks() {
    std::array<Joint2D, 2> arm{{{2.0, 0.0}, {1.0, -0.8}}};
    const std::array<JointLimits2D, 2> limits{{{-1.0, 1.0, 2.0, 6.0}, {-1.2, -0.2, 2.0, 6.0}}};
    const LinearMovingCircle2D circle{{{1.0, -0.7}, 0.04}, {1.0, 0.7}, dt};
    const auto points = forwardKinematics(arm);
    const std::array<Obstacle2D, 1> first{circle.at(0.0)}, last{circle.at(dt)};
    require(!hasObstacleCollision(points, first, 0.0) && !hasObstacleCollision(points, last, 0.0),
            "The fast obstacle must be clear at both tick endpoints");
    PlannedMotion2D follower;
    const auto result = advanceWithMovingObstacle2D(follower, arm, limits, circle, 0.0, dt);
    require(!result.advanceTime && result.motion.blocked && follower.stopState() == MotionStop2D::Emergency &&
            arm[0].angle == 0.0 && arm[1].angle == -0.8,
            "An obstacle crossing a held arm between ticks must freeze the unsafe tick");
}

void checkCrossing() {
    const MovingObstacleDemo2D demo;
    const auto initial = demo.planningScenario(demo.start, 0.0, true);
    const auto plan = planJointPath2D(initial);
    require(plan.found(), "The demo requires an initial route through the crossing");

    auto arm = demo.start;
    const auto radii = linkRadii2D(arm);
    const auto clear = [&](double time) {
        const std::array<Obstacle2D, 1> scene{demo.obstacle.at(time)};
        return !hasObstacleCollision(forwardKinematics(arm), scene, demo.settings.obstacleClearance, radii);
    };
    PlannedMotion2D follower;
    follower.usePlan(plan, initial.target);
    bool wouldHit = false;
    for (int tick = 1; tick <= 360; ++tick) {
        const auto status = follower.advance(arm, demo.limits, dt, demo.settings, initial.obstacles);
        require(!status.blocked, "The nominal route must remain valid in its original static scene");
        if (!clear(tick * dt)) { wouldHit = true; break; }
        if (status.reached) break;
    }
    require(wouldHit, "Following the nominal route would hit the moving obstacle");

    arm = demo.start;
    follower.usePlan(plan, initial.target);
    bool braked = false;
    bool replanned = false;
    double time = 0.0;
    double retryAt = 0.0;
    std::array<double, 2> previousAcceleration{};
    for (int tick = 0; tick < 900; ++tick) {
        const auto previous = arm;
        const auto step = advanceWithMovingObstacle2D(follower, arm, demo.limits, demo.obstacle,
                                                      time, dt, demo.settings);
        require(step.advanceTime && !step.motion.blocked, "The crossing must retain a certified stop");
        time += dt;
        require(clear(time), "The arm must stay clear of the obstacle throughout the crossing");
        for (std::size_t j = 0; j < arm.size(); ++j) {
            const double acceleration = (arm[j].angularVelocity - previous[j].angularVelocity) / dt;
            require(std::abs(arm[j].angularVelocity) <= demo.limits[j].maxAngularSpeed + 1e-8 &&
                    std::abs(acceleration) <= demo.limits[j].maxAngularAcceleration + 1e-7 &&
                    std::abs(acceleration - previousAcceleration[j]) <= demo.settings.maxAngularJerk * dt + 1e-7,
                    "Braking and resuming must respect speed, acceleration and jerk bounds");
            previousAcceleration[j] = acceleration;
        }
        braked = braked || follower.stopState() == MotionStop2D::Braking;
        if (follower.stopState() == MotionStop2D::Controlled && time >= retryAt) {
            require(braked && arm[0].angularVelocity == 0.0 && arm[1].angularVelocity == 0.0,
                    "Replanning must occur after a controlled stop from motion");
            auto recovery = planJointPath2D(demo.planningScenario(arm, time, false));
            if (recovery.found()) {
                follower.usePlan(std::move(recovery), initial.target);
                replanned = true;
            }
            retryAt = time + 0.25;
        }
        if (step.motion.reached) {
            require(braked && replanned, "The goal must follow a checked brake and replan");
            return;
        }
    }
    throw std::runtime_error("The replanned route did not reach the goal");
}

} // namespace

int main() {
    try {
        checkBetweenTicks();
        checkCrossing();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
