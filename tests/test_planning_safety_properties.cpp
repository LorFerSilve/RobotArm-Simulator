#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/PlanningScenario2D.hpp"
#include "robotics/kinematics/RobotConfiguration2D.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace {

using namespace robotics::kinematics;
using robotics::geometry::Box2D;
using robotics::geometry::Circle2D;
using robotics::geometry::hasObstacleCollision;
using robotics::geometry::pointHitsObstacle;
using robotics::geometry::segmentHitsObstacle;
using robotics::math::Vec2;

constexpr double pi = std::numbers::pi;
constexpr int frameLimit = 2400;
constexpr double roundoff = 1e-8;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Vec2 contactPoint(const PlanningScenario2D& scenario, Vec2 target) {
    const auto& object = *scenario.settings.targetObject;
    const double extent = object.shape == TargetShape2D::Circle ? object.radius : object.halfWidth;
    return target - Vec2{extent, 0.0}; // both fixtures approach along world +x
}

void reflectScene(PlanningScenario2D& scenario) {
    for (auto& joint : scenario.joints) joint.angle = -joint.angle;
    for (auto& limit : scenario.limits) {
        std::swap(limit.minAngle, limit.maxAngle);
        limit.minAngle = -limit.minAngle;
        limit.maxAngle = -limit.maxAngle;
    }
    scenario.settings.toolTask->angle *= -1.0;
    scenario.target.y *= -1.0;
    for (auto& obstacle : scenario.obstacles)
        std::visit([](auto& shape) { shape.center.y *= -1.0; }, obstacle);
}

void checkPose(const PlanningScenario2D& scene, std::span<const Joint2D> joints,
               std::span<const Vec2> points, Vec2 target, bool allowToolContact) {
    for (std::size_t j = 0; j < joints.size(); ++j) {
        const double angle = joints[j].angle;
        require(angle >= scene.limits[j].minAngle - roundoff &&
                angle <= scene.limits[j].maxAngle + roundoff,
                "A joint exceeded its configured angle limits");
        if (j != 0) {
            require(std::signbit(angle) == std::signbit(scene.joints[j].angle) &&
                    std::abs(angle) >= scene.settings.jointClearance - roundoff &&
                    std::abs(angle) <= pi - scene.settings.foldClearance + roundoff,
                    "A joint left its starting branch or entered a fold margin");
        }
    }
    const auto radii = linkRadii2D(joints);
    require(!hasSelfCollision(points, scene.settings.linkClearance, radii),
            "Nonadjacent links lost their clearance");
    require(!hasObstacleCollision(points, scene.obstacles, scene.settings.obstacleClearance, radii),
            "A link lost its clearance in the obstacle passage");

    const auto& object = *scene.settings.targetObject;
    const auto body = targetBody2D(object, target);
    for (std::size_t j = 0; j < joints.size(); ++j) {
        Vec2 protectedEnd = points[j + 1];
        if (allowToolContact && j + 1 == joints.size()) {
            protectedEnd = protectedEnd + (points[j] - protectedEnd) *
                (object.toolLength / joints[j].length);
        }
        require(!segmentHitsObstacle(points[j], protectedEnd, body, radii[j] + object.clearance),
                "Protected link material entered the target clearance");
    }
}

// Evaluate the actual quintic Hermite curve in its endpoint basis.
// The planner and follower evaluate it using Bezier subdivision.
double splineAngle(double start, double end, double startSlope, double endSlope, double u) {
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double displacement = u3 * (10.0 + u * (-15.0 + 6.0 * u));
    const double startSlopeWeight = u * (1.0 + u2 * (-6.0 + u * (8.0 - 3.0 * u)));
    const double endSlopeWeight = u3 * (-4.0 + u * (7.0 - 3.0 * u));
    return std::lerp(start, end, displacement) + startSlope * startSlopeWeight +
           endSlope * endSlopeWeight;
}

void checkSpline(const PlanningScenario2D& scene, const PlannedJointPath2D& plan, double dt) {
    require(plan.found() && plan.toolGoal && plan.trajectoryDuration > 0.0 &&
            plan.trajectoryDuration < frameLimit * dt &&
            plan.splineTangents.size() == plan.waypoints.size() &&
            plan.pathDistances.size() == plan.waypoints.size() &&
            plan.approachStart > 0 && plan.approachStart < plan.waypoints.size() - 1,
            "The open fixture must produce a trajectory with transit and approach");

    auto sample = scene.joints;
    const Vec2 contact = contactPoint(scene, scene.target);
    for (std::size_t segment = 0; segment + 1 < plan.waypoints.size(); ++segment) {
        const double span = plan.pathDistances[segment + 1] - plan.pathDistances[segment];
        require(std::isfinite(span) && span > 0.0 && std::isfinite(plan.pathDistances.back()) &&
                plan.pathDistances.back() > 0.0, "Invalid spline knots");
        const double duration = plan.trajectoryDuration * (span / plan.pathDistances.back());
        const int subdivisions = std::max(16, static_cast<int>(std::ceil(4.0 * duration / dt)));
        const bool approach = segment >= plan.approachStart;
        for (int i = 0; i <= subdivisions; ++i) {
            const double u = static_cast<double>(i) / subdivisions;
            for (std::size_t j = 0; j < sample.size(); ++j) {
                sample[j].angle = splineAngle(
                    plan.waypoints[segment].at(j), plan.waypoints[segment + 1].at(j),
                    span * plan.splineTangents[segment].at(j),
                    span * plan.splineTangents[segment + 1].at(j), u);
            }
            const auto points = forwardKinematics(sample);
            checkPose(scene, sample, points, scene.target, approach);
            if (approach) {
                const auto tool = toolFrame2D(points);
                const Vec2 delta = tool.position - contact;
                const double positionTolerance = scene.settings.positionTolerance;
                require(delta.x >= -scene.settings.toolTask->approachDistance - positionTolerance &&
                        delta.x <= positionTolerance && std::abs(delta.y) <= positionTolerance &&
                        std::abs(tool.angle) <= scene.settings.toolTask->angleTolerance,
                        "A between-frame tool pose left the directed approach corridor");
            }
        }
    }
}

struct Motion {
    PlannedMotion2D follower;
    std::vector<Joint2D> joints;
    std::vector<double> previousAcceleration;
};

MotionStatus2D advanceChecked(const PlanningScenario2D& scene, Motion& motion, double dt) {
    const auto before = motion.joints;
    const auto status = motion.follower.advance(motion.joints, scene.limits,
                                                dt, scene.settings, scene.obstacles);
    if (status.blocked)
        throw std::runtime_error(std::string("Open passage motion stopped: ") +
                                 planningFailureMessage(motion.follower.failureReason()));
    checkPose(scene, motion.joints, forwardKinematics(motion.joints), motion.follower.target(), true);
    for (std::size_t j = 0; j < motion.joints.size(); ++j) {
        const double speed = motion.joints[j].angularVelocity;
        const double acceleration = (speed - before[j].angularVelocity) / dt;
        const double jerk = (acceleration - motion.previousAcceleration[j]) / dt;
        const double speedLimit = std::min(scene.limits[j].maxAngularSpeed, scene.settings.maxAngularSpeed);
        const double displacement = std::abs(motion.joints[j].angle - before[j].angle);
        require(std::abs(speed) <= speedLimit + roundoff &&
                displacement <= speedLimit * dt + roundoff,
                "Executed motion exceeded a speed limit");
        require(std::abs(acceleration) <= std::min(scene.limits[j].maxAngularAcceleration,
                                                  scene.settings.maxAngularAcceleration) + 1e-6,
                "Executed motion exceeded an acceleration limit");
        require(std::abs(jerk) <= scene.settings.maxAngularJerk + 1e-4,
                "Executed motion exceeded the jerk limit");
        motion.previousAcceleration[j] = acceleration;
    }
    return status;
}

void checkArrival(const PlanningScenario2D& scene, const Motion& motion, Vec2 target) {
    const auto tool = toolFrame2D(forwardKinematics(motion.joints));
    require((tool.position - contactPoint(scene, target)).length() <= scene.settings.positionTolerance &&
            std::abs(tool.angle) <= scene.settings.toolTask->angleTolerance,
            "Arrival did not match the requested contact pose");
    require(pointHitsObstacle(tool.position, targetBody2D(*scene.settings.targetObject, target),
                              motion.joints.back().linkRadius),
            "The tool capsule did not make contact");
    require(std::all_of(motion.joints.begin(), motion.joints.end(),
                        [](const auto& joint) { return joint.angularVelocity == 0.0; }),
            "The arm did not come to rest at contact");
}

Motion checkOpenPassage(const PlanningScenario2D& scene, const PlannedJointPath2D& plan, double dt) {
    Motion motion{{}, scene.joints, std::vector<double>(scene.joints.size())};
    motion.follower.usePlan(plan, scene.target);
    const double contactX = contactPoint(scene, scene.target).x;
    const double approachTime = plan.trajectoryDuration *
        (plan.pathDistances[plan.approachStart] / plan.pathDistances.back());
    std::optional<Motion> moving;
    for (int frame = 0; frame < frameLimit; ++frame) {
        const auto status = advanceChecked(scene, motion, dt);
        if (!moving && (frame + 1) * dt >= approachTime) {
            const double x = forwardKinematics(motion.joints).back().x;
            if (x >= contactX - 0.10 && x <= contactX - 0.06 &&
                std::any_of(motion.joints.begin(), motion.joints.end(),
                            [](const auto& joint) { return std::abs(joint.angularVelocity) > 0.02; }))
                moving = motion;
        }
        if (status.reached) {
            checkArrival(scene, motion, scene.target);
            require(moving.has_value(), "The fixture must capture motion inside the passage");
            return std::move(*moving);
        }
    }
    throw std::runtime_error("Tool did not reach contact through the open passage");
}

void checkRetarget(const PlanningScenario2D& scene, Motion motion, double dt) {
    const Vec2 provisional = scene.target + Vec2{0.02, 0.0};
    const Vec2 latest = scene.target + Vec2{0.045, 0.0};
    auto& follower = motion.follower;
    follower.setTarget(motion.joints, scene.limits, provisional, scene.settings, scene.obstacles);
    require(follower.stopState() == MotionStop2D::Braking && !follower.pathAvailable(),
            "A moving tool must brake before a replacement path becomes available");
    const auto firstBrakeStep = advanceChecked(scene, motion, dt);
    require(!firstBrakeStep.reached && follower.stopState() == MotionStop2D::Braking,
            "A first brake step must preserve the ongoing controlled stop");
    follower.setTarget(motion.joints, scene.limits, latest, scene.settings, scene.obstacles);
    for (int frame = 0; frame < frameLimit && follower.stopState() == MotionStop2D::Braking; ++frame)
        require(!advanceChecked(scene, motion, dt).reached, "Braking falsely reported arrival");

    require(follower.stopState() == MotionStop2D::Controlled && !follower.pathAvailable() &&
            std::all_of(motion.joints.begin(), motion.joints.end(),
                        [](const auto& joint) { return joint.angularVelocity == 0.0; }),
            "Retargeting must produce a controlled rest before replanning");
    for (int frame = 0; frame < frameLimit; ++frame) {
        if (advanceChecked(scene, motion, dt).reached) {
            checkArrival(scene, motion, latest);
            return;
        }
    }
    throw std::runtime_error("The follower did not reach the latest target after braking");
}

void checkClosedPassage(PlanningScenario2D scene, const PlannedJointPath2D& openPlan, double dt) {
    // The open scene has 6 mm spare clearance at each wall. Move only
    // the circle to create a pinch inside the permitted approach corridor.
    auto& wall = std::get<Circle2D>(scene.obstacles.front());
    wall.center.y -= std::copysign(0.026, scene.target.y);
    const auto radii = linkRadii2D(scene.joints);
    const auto start = forwardKinematics(scene.joints);
    require(!hasObstacleCollision(start, scene.obstacles, scene.settings.obstacleClearance, radii),
            "The closed-passage fixture must start clear");
    const auto blockedPlan = planJointPath2D(scene);
    require(!blockedPlan.found() && blockedPlan.failure == PlanningFailure2D::ApproachBlocked,
            "Planning through the closed approach corridor must fail");

    PlannedMotion2D follower;
    follower.usePlan(openPlan, scene.target);
    auto arm = scene.joints;
    for (int frame = 0; frame < frameLimit; ++frame) {
        const auto before = arm;
        const auto status = follower.advance(arm, scene.limits, dt, scene.settings, scene.obstacles);
        require(!status.reached, "A previously accepted path falsely reported arrival through the pinch");
        if (status.blocked) {
            require(follower.stopState() == MotionStop2D::Emergency &&
                    follower.failureReason() == PlanningFailure2D::UnsafeMotionStep,
                    "The pinch must latch an emergency stop during execution");
            for (std::size_t j = 0; j < arm.size(); ++j) {
                require(arm[j].angle == before[j].angle && arm[j].angularVelocity == 0.0,
                        "Rejecting an unsafe step must stop before changing the pose");
            }
            const auto held = follower.advance(arm, scene.limits, dt, scene.settings, scene.obstacles);
            require(held.blocked && !held.reached && follower.stopState() == MotionStop2D::Emergency &&
                    std::equal(arm.begin(), arm.end(), before.begin(),
                               [](const auto& current, const auto& original) {
                                   return current.angle == original.angle && current.angularVelocity == 0.0;
                               }),
                    "The rejected path must remain stopped on subsequent frames");
            return;
        }
        checkPose(scene, arm, forwardKinematics(arm), scene.target, true);
    }
    throw std::runtime_error("The closed scene never rejected the obsolete path");
}

} // namespace

int main(int argc, char* argv[]) {
    try {
        require(argc == 2, "Expected the saved approach scenario");
        const auto capture = loadPlanningScenario2D(argv[1]);
        require(capture.joints.size() == 3 && capture.settings.targetObject &&
                capture.settings.toolTask && capture.obstacles.size() == 2 &&
                std::holds_alternative<Circle2D>(capture.obstacles[0]) &&
                std::holds_alternative<Box2D>(capture.obstacles[1]),
                "The saved fixture must contain a three-joint tool approach between two walls");
        for (const auto shape : {TargetShape2D::Circle, TargetShape2D::Rectangle}) {
            for (const bool reflected : {false, true}) {
                auto scene = capture;
                scene.settings.targetObject->shape = shape;
                if (reflected) reflectScene(scene);
                const double dt = reflected ? 0.01 : 1.0 / 60.0;
                std::cout << (shape == TargetShape2D::Circle ? "Circle" : "Rectangle")
                          << (reflected ? ", reflected, 100 Hz" : ", original, 60 Hz") << '\n';
                const auto plan = planJointPath2D(scene);
                if (!plan.found()) std::cerr << planningFailureMessage(plan.failure) << '\n';
                checkSpline(scene, plan, dt);
                checkRetarget(scene, checkOpenPassage(scene, plan, dt), dt);
                checkClosedPassage(scene, plan, dt);
            }
        }
        std::cout << "Planning and execution safety properties passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
