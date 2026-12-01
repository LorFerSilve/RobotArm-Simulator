#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/PathPlanning3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <stdexcept>
#include <stop_token>

namespace {

using namespace robotics::kinematics;
using robotics::geometry::Box3D;
using robotics::geometry::Sphere3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Vec3 xAxis{1.0, 0.0, 0.0};
constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkPath(const PlannedJointPath3D& path, std::span<const Joint3D> arm,
               std::span<const JointLimits3D> limits, const CollisionScene3D& scene,
               const Transform3D& base = {}) {
    require(path.found() && path.failure == PlanningFailure3D::None, "Expected a feasible path");
    std::vector<Joint3D> sample(arm.begin(), arm.end());
    for (std::size_t edge = 0; edge < path.waypoints.size(); ++edge) {
        const auto& to = path.waypoints[edge];
        const auto& from = edge == 0 ? to : path.waypoints[edge - 1];
        require(to.size() == arm.size(), "Waypoints must include one angle per joint");
        require(sweptArmClear3D(arm, from, to, scene, base), "Every planned edge must certify");
        for (int i = 0; i <= 20; ++i) {
            for (std::size_t j = 0; j < arm.size(); ++j) {
                sample[j].angle = std::lerp(from[j], to[j], i / 20.0);
                require(sample[j].angle >= limits[j].minAngle && sample[j].angle <= limits[j].maxAngle,
                        "A planned configuration exceeded the joint limits");
            }
            require(armClear3D(sample, scene, base), "A sampled planned configuration is in collision");
        }
    }
    for (std::size_t j = 0; j < arm.size(); ++j)
        require(path.waypoints.front()[j] == arm[j].angle, "Path must begin at the supplied pose");
}

void checkDetour() {
    std::array arm{Joint3D{zAxis, -0.75},
                   Joint3D{yAxis, 0.0, Transform3D::fromTranslation({2.0, 0.0, 0.0})}};
    constexpr std::array limits{JointLimits3D{-1.0, 1.0}, JointLimits3D{0.0, 0.9}};
    constexpr std::array start{-0.75, 0.0};
    constexpr std::array goal{0.75, 0.0};
    CollisionScene3D scene;
    scene.obstacles.push_back(Sphere3D{{1.3, 0.0, 0.0}, 0.3});
    scene.linkRadii = {0.05, 0.06};
    scene.obstacleClearance = 0.01;

    const auto direct = planJointPath3D(arm, limits, goal);
    require(direct.found() && direct.waypoints.size() == 2, "An open scene must use the direct edge");
    require(!sweptArmClear3D(arm, start, goal, scene), "The scene must block the direct edge");
    constexpr std::array tilted{-0.75, 0.65};
    constexpr std::array across{0.75, 0.65};
    require(sweptArmClear3D(arm, start, tilted, scene) &&
            sweptArmClear3D(arm, tilted, across, scene) &&
            sweptArmClear3D(arm, across, goal, scene),
            "The fixture must admit a certified route outside the initial plane");

    const auto detour = planJointPath3D(arm, limits, goal, scene);
    checkPath(detour, arm, limits, scene);
    require(detour.waypoints.size() > 2 &&
            std::equal(goal.begin(), goal.end(), detour.waypoints.back().begin()),
            "RRT-Connect must end at the exact requested configuration");
    require(std::any_of(detour.waypoints.begin(), detour.waypoints.end(),
                        [](const auto& angles) { return angles[1] > 0.2; }),
            "The detour must tilt the link out of its initial plane");
    require(planJointPath3D(arm, limits, goal, scene).waypoints == detour.waypoints,
            "Identical requests must produce a repeatable route");

    auto goalArm = arm;
    goalArm[0].angle = goal[0];
    const auto toolGoal = forwardKinematics3D(goalArm).back();
    PlanningSettings3D poseSettings;
    poseSettings.maxIkAttempts = 4;
    poseSettings.ik.positionTolerance = 1e-7;
    poseSettings.ik.orientationTolerance = 1e-7;
    const auto poseDetour = planPosePath3D(arm, limits, toolGoal, scene, poseSettings);
    checkPath(poseDetour, arm, limits, scene);
    require(poseDetour.waypoints.size() > 2 &&
            poseDetour.terminalPositionError <= poseSettings.ik.positionTolerance &&
            poseDetour.terminalOrientationError <= poseSettings.ik.orientationTolerance,
            "A pose goal behind the sphere must use a spatial detour");

    PlanningSettings3D directOnly;
    directOnly.maxRrtIterations = 0;
    const auto exhausted = planJointPath3D(arm, limits, goal, scene, directOnly);
    require(!exhausted.found() && exhausted.failure == PlanningFailure3D::PathSearchExhausted,
            "A blocked edge with no search budget must return no path");
    const std::array lockedTilt{limits[0], JointLimits3D{0.0, 0.0}};
    PlanningSettings3D bounded;
    bounded.maxRrtIterations = 32;
    const auto disconnected = planJointPath3D(arm, lockedTilt, goal, scene, bounded);
    require(!disconnected.found() && disconnected.failure == PlanningFailure3D::PathSearchExhausted,
            "RRT-Connect must fail when the joint limits block the only detour");

    constexpr std::array blocked{0.0, 0.0};
    const auto collidingGoal = planJointPath3D(arm, limits, blocked, scene);
    require(!collidingGoal.found() && collidingGoal.failure == PlanningFailure3D::GoalInCollision,
            "A colliding goal must be diagnosed before search");
    constexpr std::array outside{1.1, 0.0};
    require(planJointPath3D(arm, limits, outside, scene).failure == PlanningFailure3D::GoalOutOfLimits,
            "An out-of-range goal must be rejected");
    const auto atGoal = planJointPath3D(arm, limits, start, scene);
    require(atGoal.found() && atGoal.waypoints.size() == 1, "An already reached goal must stay put");
    std::stop_source stop;
    stop.request_stop();
    const auto cancelled = planJointPath3D(arm, limits, goal, scene, {}, {}, stop.get_token());
    require(!cancelled.found() && cancelled.failure == PlanningFailure3D::Cancelled,
            "Cancellation must leave no path");

    arm[0].angle = 0.0;
    require(planJointPath3D(arm, limits, goal, scene).failure == PlanningFailure3D::StartInCollision,
            "A colliding start must be diagnosed before search");
    arm[0].angle = -1.01;
    require(planJointPath3D(arm, limits, goal, scene).failure == PlanningFailure3D::StartOutOfLimits,
            "A start outside the configured ranges must be rejected");
}

void checkCartesianGoals() {
    const auto base = Transform3D::fromTranslation({0.3, -0.4, 0.2}) *
                      Transform3D::fromAxisAngle(xAxis, 0.35);
    const std::array arm{
        Joint3D{zAxis, 0.2},
        Joint3D{zAxis, -0.3, Transform3D::fromTranslation(xAxis) *
                             Transform3D::fromAxisAngle(xAxis, 0.3)}
    };
    const std::array limits{JointLimits3D{0.2, 0.2}, JointLimits3D{-0.4, 0.85}};
    auto targetArm = arm;
    targetArm[1].angle = 0.85;
    const auto goal = forwardKinematics3D(targetArm, base).back();
    CollisionScene3D scene;
    scene.obstacles.push_back(Box3D{{1.0, -1.2, 0.2}, {0.15, 0.1, 0.2}});
    PlanningSettings3D settings;
    settings.ik.positionTolerance = 1e-7;
    settings.ik.orientationTolerance = 1e-7;
    for (const bool poseGoal : {false, true}) {
        const auto result = poseGoal ? planPosePath3D(arm, limits, goal, scene, settings, base) :
                                      planPositionPath3D(arm, limits, goal.translation(), scene, settings, base);
        checkPath(result, arm, limits, scene, base);
        const auto& finalAngles = result.waypoints.back();
        require(finalAngles[0] == arm[0].angle, "A locked joint must stay fixed throughout IK and planning");
        auto solved = arm;
        solved[1].angle = finalAngles[1];
        const auto tool = forwardKinematics3D(solved, base).back();
        require((tool.translation() - goal.translation()).length() <= settings.ik.positionTolerance &&
                result.terminalPositionError <= settings.ik.positionTolerance,
                "The planned configuration must attain the Cartesian point");
        if (poseGoal)
            require(tool.rotationVectorTo(goal).length() <= settings.ik.orientationTolerance &&
                    result.terminalOrientationError <= settings.ik.orientationTolerance,
                    "The pose path must attain the requested tool orientation");
    }

    scene.obstacles.push_back(Sphere3D{goal.translation(), 0.1});
    const auto colliding = planPosePath3D(arm, limits, goal, scene, settings, base);
    require(!colliding.found() && colliding.failure == PlanningFailure3D::GoalInCollision,
            "IK at a blocked tool pose must not produce a route");
    auto fixedLimits = limits;
    fixedLimits[1] = {arm[1].angle, arm[1].angle};
    settings.maxIkAttempts = 2;
    const auto noIk = planPositionPath3D(arm, fixedLimits, goal.translation(), {}, settings, base);
    require(!noIk.found() && noIk.failure == PlanningFailure3D::IKSearchExhausted,
            "A fully locked arm cannot deliver a different tool position");
}

} // namespace

int main() {
    try {
        checkDetour();
        checkCartesianGoals();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
