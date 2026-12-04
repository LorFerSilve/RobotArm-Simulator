#include "DemoScene3D.hpp"

#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace robotarm::demo {
namespace {

using robotics::kinematics::JointLimits3D;
using robotics::kinematics::PlanningSettings3D;
using robotics::math::Vec3;
using Angles = std::array<double, 3>;
using Failure = robotics::kinematics::PlanningFailure3D;

constexpr double turn = 2.0 * std::numbers::pi;
constexpr double positionTolerance = robotics::kinematics::IKSettings3D{}.positionTolerance;

// The demo ranges span at most one revolution. Keep both representations
// near the ends of a range and test any clamped pose against the tool tolerance.
std::array<double, 2> anglesInRange(double principal, const JointLimits3D& limit) {
    const double center = std::midpoint(limit.minAngle, limit.maxAngle);
    const double nearest = center + std::remainder(principal - center, turn);
    const double alternate = nearest + (nearest < center ? turn : -turn);
    return {std::clamp(nearest, limit.minAngle, limit.maxAngle),
            std::clamp(alternate, limit.minAngle, limit.maxAngle)};
}

} // namespace

robotics::kinematics::PlannedJointPath3D DemoScene3D::planFrom(
    const Angles& angles, Vec3 target, std::stop_token stop) const {
    using robotics::kinematics::planJointPath3D;
    using robotics::kinematics::planPositionPath3D;
    if (stop.stop_requested()) return {.failure = Failure::Cancelled};
    if (!target.isFinite()) throw std::invalid_argument("3D demo requires a finite goal");

    const auto arm = poseAt(angles);
    auto held = planJointPath3D(arm, limits, angles, collision, {}, {}, stop);
    if (!held.found()) return held;
    held.terminalPositionError = (tipAt(angles) - target).length();
    if (held.terminalPositionError <= positionTolerance) return held;

    const double length1 = start[1].linkAtZero.translation().x;
    const double length2 = start[2].linkAtZero.translation().x;
    const double radial = std::hypot(target.x, target.y);
    const double height = target.z - start[0].linkAtZero.translation().z;
    const double distance = std::hypot(radial, height);
    if (distance > length1 + length2 + positionTolerance ||
        distance < std::abs(length1 - length2) - positionTolerance)
        return {.failure = Failure::PositionOutOfReach};

    // On the base axis, yaw is free. Let the bounded numerical search explore
    // it for clearance rather than forcing a single base direction.
    if (radial < 1e-8) return planPositionPath3D(arm, limits, target, collision, {}, {}, stop);

    const double cosElbow = (distance * distance - length1 * length1 - length2 * length2) /
                            (2.0 * length1 * length2);
    const double elbowMagnitude = std::acos(std::clamp(cosElbow, -1.0, 1.0));
    const double bearing = std::atan2(target.y, target.x);
    std::vector<Angles> goals;
    for (const double signedRadial : {radial, -radial}) {
        const double yaw = bearing + (signedRadial < 0.0 ? std::numbers::pi : 0.0);
        for (const double elbow : {elbowMagnitude, -elbowMagnitude}) {
            // Positive rotation about local Y lowers a link in world Z.
            const double pitch = std::atan2(-height, signedRadial) -
                                 std::atan2(length2 * std::sin(elbow), length1 + length2 * std::cos(elbow));
            for (const double baseAngle : anglesInRange(yaw, limits[0])) {
                for (const double shoulder : anglesInRange(pitch, limits[1])) {
                    for (const double elbowAngle : anglesInRange(elbow, limits[2])) {
                        const Angles goalAngles{baseAngle, shoulder, elbowAngle};
                        if (std::find(goals.begin(), goals.end(), goalAngles) == goals.end() &&
                            (tipAt(goalAngles) - target).length() <= positionTolerance)
                            goals.push_back(goalAngles);
                    }
                }
            }
        }
    }
    if (stop.stop_requested()) return {.failure = Failure::Cancelled};
    if (goals.empty()) return {.failure = Failure::PositionOutOfReach};

    const auto travel = [&angles](const Angles& goalAngles) {
        double sum = 0.0;
        for (std::size_t j = 0; j < goalAngles.size(); ++j) {
            const double delta = goalAngles[j] - angles[j];
            sum += delta * delta;
        }
        return sum;
    };
    std::stable_sort(goals.begin(), goals.end(), [&](const Angles& a, const Angles& b) { return travel(a) < travel(b); });

    const auto planTo = [&](const Angles& goalAngles, std::size_t iterations) {
        auto plan = planJointPath3D(arm, limits, goalAngles, collision,
                                    PlanningSettings3D{.maxRrtIterations = iterations}, {}, stop);
        if (plan.found()) plan.terminalPositionError = (tipAt(goalAngles) - target).length();
        return plan;
    };
    std::vector<Angles> detourGoals;
    for (const auto& goalAngles : goals) {
        auto plan = planTo(goalAngles, 0);
        if (plan.failure == Failure::PathSearchExhausted) detourGoals.push_back(goalAngles);
        else if (plan.failure != Failure::GoalInCollision) return plan;
    }
    if (detourGoals.empty()) return {.failure = Failure::GoalInCollision};

    // Test every direct edge before using the shared detour budget.
    const auto budget = PlanningSettings3D{}.maxRrtIterations / detourGoals.size();
    for (const auto& goalAngles : detourGoals) {
        auto plan = planTo(goalAngles, budget);
        if (plan.failure != Failure::PathSearchExhausted) return plan;
    }
    return {.failure = Failure::PathSearchExhausted};
}

} // namespace robotarm::demo
