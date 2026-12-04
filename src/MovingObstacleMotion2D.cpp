#include "robotics/kinematics/MovingObstacleMotion2D.hpp"

#include "robotics/kinematics/ForwardKinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robotics::kinematics {

MovingObstacleStep2D advanceWithMovingObstacle2D(
    PlannedMotion2D& motion, std::span<Joint2D> joints, std::span<const JointLimits2D> limits,
    const geometry::LinearMovingCircle2D& obstacle, double time, double dt,
    const MotionSettings2D& settings, std::span<const geometry::Obstacle2D> obstacles) {
    if (joints.size() < 2 || joints.size() != limits.size() || !std::isfinite(time) || time < 0.0 ||
        !std::isfinite(dt) || dt <= 0.0 || dt > 0.1 || !(time + dt > time))
        throw std::invalid_argument("Moving obstacle motion requires matching joints and a valid tick");

    std::vector<geometry::Obstacle2D> scene(obstacles.begin(), obstacles.end());
    scene.emplace_back(obstacle.at(time));
    const auto radii = linkRadii2D(joints);
    const auto canHold = [&](std::span<const Joint2D> pose, const geometry::Obstacle2D& envelope) {
        if (std::any_of(pose.begin(), pose.end(), [](const Joint2D& joint) { return joint.angularVelocity != 0.0; }))
            return false;
        scene.back() = envelope;
        const auto points = forwardKinematics(pose);
        return !hasSelfCollision(points, settings.linkClearance, radii) &&
               !geometry::hasObstacleCollision(points, scene, settings.obstacleClearance, radii);
    };
    const auto step = [&](PlannedMotion2D& follower, std::span<Joint2D> pose, double tickTime) {
        // A static envelope contains the circle throughout this tick. The
        // existing follower tests the full robot curve against that envelope.
        scene.back() = obstacle.sweptOver(tickTime, tickTime + dt);
        return follower.advance(pose, limits, dt, settings, scene);
    };
    const auto stopIsSafe = [&](PlannedMotion2D follower, std::vector<Joint2D> pose, double tickTime) {
        follower.requestStop();
        constexpr int maxBrakeTicks = 360;
        for (int tick = 0; tick < maxBrakeTicks && follower.stopState() == MotionStop2D::Braking; ++tick) {
            if (step(follower, pose, tickTime).blocked) return false;
            tickTime += dt;
        }
        // Once stopped, the obstacle must also clear the whole held arm while
        // the planner works and while the rest of the crossing completes.
        return follower.stopState() == MotionStop2D::Controlled &&
               canHold(pose, obstacle.remainingEnvelope(tickTime));
    };
    const auto reject = [&] {
        motion.emergencyStop(joints);
        return MovingObstacleStep2D{{.blocked = true, .constrained = true}, false};
    };
    const auto applyStep = [&] {
        const auto status = step(motion, joints, time);
        return MovingObstacleStep2D{status, !status.blocked};
    };

    const auto stop = motion.stopState();
    if (stop == MotionStop2D::Emergency) return reject();
    if (stop == MotionStop2D::Controlled || (stop == MotionStop2D::None && !motion.pathAvailable())) {
        if (!canHold(joints, obstacle.sweptOver(time, time + dt))) return reject();
        return {{}, true};
    }

    if (stop == MotionStop2D::None) {
        auto next = motion;
        std::vector<Joint2D> pose(joints.begin(), joints.end());
        // Do not commit the next tick if it would lose the option to brake.
        if (!step(next, pose, time).blocked && stopIsSafe(std::move(next), std::move(pose), time + dt))
            return applyStep();
    }

    if (!stopIsSafe(motion, {joints.begin(), joints.end()}, time)) return reject();
    motion.requestStop();
    return motion.stopState() == MotionStop2D::Controlled ? MovingObstacleStep2D{{}, true} : applyStep();
}

} // namespace robotics::kinematics
