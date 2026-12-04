#include "JointSpaceRrt.hpp"
#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/PathPlanning2D.hpp"
#include "robotics/kinematics/SweptCollision2D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <numbers>
#include <random>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using namespace robotics::kinematics;
using robotics::kinematics::detail::JointAngles;
using robotics::kinematics::detail::connectJointPaths;
using robotics::kinematics::detail::samplePreferredAngles;
using robotics::geometry::Box2D;
using robotics::geometry::Circle2D;
using robotics::geometry::Obstacle2D;
using robotics::geometry::hasObstacleCollision;
using robotics::geometry::pointHitsObstacle;
using robotics::math::Vec2;

constexpr double pi = std::numbers::pi;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkPreferredRrtSamples() {
    const auto drawSample = [](std::size_t iteration, std::span<const double> sequence) {
        JointAngles sample(1), proposal(1);
        std::size_t draws = 0;
        samplePreferredAngles(sample, proposal, iteration,
            [&](JointAngles& angles) {
                require(draws < sequence.size(), "Sampling must respect the draw limit");
                angles.front() = sequence[draws++];
            }, [](const JointAngles& angles) { return angles.front() <= 1.0; });
        return std::pair{sample.front(), draws};
    };
    const std::array preferred{2.0, 0.5};
    require(drawSample(0, preferred) == std::pair{0.5, std::size_t{2}},
            "An informed turn must take a preferred proposal when available");
    require(drawSample(2, preferred) == std::pair{2.0, std::size_t{1}},
            "Both trees must get regular full-range turns");
    const std::array outside{2.0, 3.0, 4.0, 5.0};
    require(drawSample(1, outside) == std::pair{2.0, outside.size()},
            "When no proposal fits, keep the full-range draw");
}

void checkSharedRrtBudget() {
    const JointAngles start{0.0};
    const std::array goals{JointAngles{-1.0}, JointAngles{1.5}};
    const auto checkedEdge = [](const JointAngles& a, const JointAngles& b, bool forward) {
        const double from = (forward ? a : b).front();
        const double to = (forward ? b : a).front();
        if (from <= -0.75 && to <= -0.75) return true;
        // The first goal is disconnected. For the other, the gate requires
        // a shorter edge than the first iteration's connection can make.
        return from >= 0.0 && from <= to &&
               (from >= 0.48 || to <= 0.48 || to - from < 0.2);
    };
    const auto search = [&](std::size_t budget, std::size_t stopAfter) {
        std::mt19937 rng{0x526f626fU};
        std::size_t iterations = 0;
        std::vector<JointAngles> path;
        const auto unused = connectJointPaths(start, goals, rng, {budget, budget, 1, 1},
            [&](JointAngles& sample, std::mt19937&, std::size_t) {
                ++iterations;
                sample.front() = 0.5;
            }, checkedEdge, [&] { return iterations >= stopAfter; },
            [&](std::vector<JointAngles> candidate) {
                path = std::move(candidate);
                return true;
            });
        require(iterations == std::min(budget, stopAfter),
                "The RRT iterations must be limited across all goals");
        require(unused == budget - iterations, "The planner may only reuse unspent growth iterations");
        return path;
    };
    require(search(3, 5).empty(), "The search must stop when the shared budget is exhausted");
    require(search(4, 3).empty(), "Cancellation must stop a pending detour");
    const auto path = search(4, 5);
    require(!path.empty() && path.front() == start && path.back() == goals.back(),
            "The later goal must keep its progress and connect within the shared budget");
    for (std::size_t i = 1; i < path.size(); ++i)
        require(checkedEdge(path[i - 1], path[i], true), "The resumed path must use checked edges");
}

void checkRedundantDetour() {
    constexpr double pi = std::numbers::pi;
    constexpr std::array start{0.3, -0.7, 0.8}, knownGoal{0.607, -2.203, 1.783};
    constexpr std::array<Joint2D, 3> arm{{
        {1.25, start[0]}, {0.75, start[1]}, {1.1, start[2]}
    }};
    // The raw ranges include many turns and both branches. Only the
    // connected interval containing each starting internal angle is usable.
    constexpr std::array<JointLimits2D, 3> broadLimits{{
        {-1.0, 1.4, 2, 6}, {-1000.0, 1000.0, 2, 6}, {-1000.0, 1000.0, 2, 6}
    }};
    const std::array<Obstacle2D, 1> scene{Circle2D{{1.353, -0.201}, 0.04}};
    MotionSettings2D settings;
    settings.obstacleClearance = 0.04;
    std::vector<Vec2> points;
    forwardKinematics(arm, knownGoal, points);
    const Vec2 target = points.back();
    require(sweptArmClear2D(arm, start, knownGoal, scene, settings.linkClearance,
                            settings.obstacleClearance),
            "The reference goal must have a certified safe path");
    const auto plan = planJointPath2D(arm, broadLimits, target, settings, scene);
    require(plan.found(), "Broad raw limits must not starve the safe redundant IK search");
    require(plan.terminalError <= settings.positionTolerance,
            "The alternate IK pose must reach the same tool position");

    const auto withinBranches = [&](std::span<const double> q) {
        constexpr double roundoff = 1e-10;
        return q.size() == arm.size() &&
               q[0] >= broadLimits[0].minAngle - roundoff &&
               q[0] <= broadLimits[0].maxAngle + roundoff &&
               q[1] >= -pi + settings.foldClearance - roundoff &&
               q[1] <= -settings.jointClearance + roundoff &&
               q[2] >= settings.jointClearance - roundoff &&
               q[2] <= pi - settings.foldClearance + roundoff;
    };
    for (const auto& q : plan.waypoints)
        require(withinBranches(q), "All planned waypoints must stay on the starting branches");

    if (!plan.splineTangents.empty()) {
        for (std::size_t i = 0; i + 1 < plan.waypoints.size(); ++i) {
            const double offset = 0.4 * (plan.pathDistances[i + 1] - plan.pathDistances[i]);
            std::array<double, 3> outgoing{}, incoming{};
            for (std::size_t j = 0; j < arm.size(); ++j) {
                outgoing[j] = plan.waypoints[i][j] + offset * plan.splineTangents[i][j];
                incoming[j] = plan.waypoints[i + 1][j] - offset * plan.splineTangents[i + 1][j];
            }
            require(withinBranches(outgoing) && withinBranches(incoming),
                    "Spline control points must bound the whole curve inside the joint branches");
        }
    }

    // The certified reference edge also provides an independent scale for
    // the tool travel. The selected safe route should be comparably short.
    Vec2 previous = forwardKinematics(arm).back();
    double referenceDistance = 0.0;
    for (int step = 1; step <= 128; ++step) {
        const double t = step / 128.0;
        std::array<double, 3> q{};
        for (std::size_t i = 0; i < q.size(); ++i)
            q[i] = std::lerp(start[i], knownGoal[i], t);
        forwardKinematics(arm, q, points);
        referenceDistance += (points.back() - previous).length();
        previous = points.back();
    }
    require(plan.endEffectorDistance <= referenceDistance + 0.02,
            "The selected detour should retain short Cartesian tool travel");

    auto pose = arm;
    PlannedMotion2D follower;
    follower.usePlan(plan, target);
    for (int frame = 0; frame < 1800; ++frame) {
        const auto status = follower.advance(pose, broadLimits, 1.0 / 60.0, settings, scene);
        const std::array angles{pose[0].angle, pose[1].angle, pose[2].angle};
        require(!status.blocked && withinBranches(angles),
                "The recovered path must execute without a forbidden branch transition");
        forwardKinematics(pose, angles, points);
        require(!hasSelfCollision(points, settings.linkClearance) &&
                !hasObstacleCollision(points, scene, settings.obstacleClearance),
                "The shorter route must preserve every collision constraint");
        if (status.reached) return;
    }
    throw std::runtime_error("The redundant detour must reach the target");
}

void checkJointLimitDetour() {
    constexpr double length = 1.25;
    constexpr double linkRadius = 0.025;
    constexpr double maxElbow = 1.8;
    constexpr std::array start{-1.38, 0.6}, finish{0.75, 0.6};
    constexpr std::array<Joint2D, 2> arm{{
        {length, start[0], 0.0, linkRadius}, {length, start[1], 0.0, linkRadius}
    }};
    constexpr std::array<JointLimits2D, 2> limits{{{-1.5, 0.9, 2, 6}, {0.25, maxElbow, 2, 6}}};
    constexpr MotionSettings2D settings{.obstacleClearance = 0.05};

    // At full fold the tip stays inside this radius while the shoulder turns.
    // Leave an additional millimetre beyond the configured surface clearance.
    const double foldedReach = 2.0 * length * std::cos(maxElbow / 2.0);
    const double wallLeft = foldedReach + linkRadius + settings.obstacleClearance + 0.001;
    constexpr double wallHalfWidth = 0.65;
    const Box2D wall{{wallLeft + wallHalfWidth, 0.0}, wallHalfWidth, 0.6};
    const std::array<Obstacle2D, 1> scene{wall};
    const auto edgeClear = [&](const auto& a, const auto& b) {
        return sweptArmClear2D(arm, a, b, scene, settings.linkClearance, settings.obstacleClearance);
    };
    const std::array beforeWall{start[0], maxElbow}, afterWall{finish[0], maxElbow};
    require(edgeClear(start, beforeWall) && edgeClear(beforeWall, afterWall) && edgeClear(afterWall, finish),
            "The reference detour at the permitted elbow limit must be certified clear");
    require(!edgeClear(start, finish), "The direct motion must hit the wall");

    std::vector<Vec2> points;
    forwardKinematics(arm, finish, points);
    const auto target = points.back();
    auto plan = planJointPath2D(arm, limits, target, settings, scene);
    require(plan.found(), "The bounded planner must recover the narrow joint-limit detour");

    const auto radii = linkRadii2D(arm);
    auto pose = arm;
    PlannedMotion2D follower;
    follower.usePlan(std::move(plan), target);
    bool reached = false;
    for (int tick = 0; tick < 1800 && !reached; ++tick) {
        const auto status = follower.advance(pose, limits, 1.0 / 60.0, settings, scene);
        require(!status.blocked, "The certified detour must be executable");
        for (std::size_t j = 0; j < pose.size(); ++j)
            require(pose[j].angle >= limits[j].minAngle && pose[j].angle <= limits[j].maxAngle,
                    "Following the narrow detour must respect the joint limits");
        require(!hasObstacleCollision(forwardKinematics(pose), scene, settings.obstacleClearance, radii),
                "Following the narrow detour must preserve obstacle clearance");
        reached = status.reached;
    }
    require(reached, "The narrow detour must deliver the tool to the target");

    // At y = 0 the smallest possible tool x is foldedReach. The wall spans
    // from just inside that pose's clearance to beyond the arm's full reach.
    auto closerWall = wall;
    closerWall.center.x -= 0.002;
    const std::array<Obstacle2D, 1> closedScene{closerWall};
    require(!hasObstacleCollision(forwardKinematics(arm), closedScene, settings.obstacleClearance, radii) &&
            !hasObstacleCollision(points, closedScene, settings.obstacleClearance, radii),
            "Closing the passage must leave the start and goal individually clear");
    const auto blocked = planJointPath2D(arm, limits, target, settings, closedScene);
    require(!blocked.found() && blocked.failure == PlanningFailure2D::PathSearchExhausted,
            "The search must report failure when the required clearance closes the passage");
}

void checkOtherBranchIsNotReachable() {
    constexpr std::array<Joint2D, 3> arm{{{1.0, 0.0}, {0.8, 0.7}, {0.6, 0.5}}};
    constexpr std::array<JointLimits2D, 3> limits{{
        {-0.025, 0.025, 2, 6}, {-1.0, 1.0, 2, 6}, {0.48, 0.52, 2, 6}
    }};
    auto otherBranch = arm;
    otherBranch[1].angle = -0.7;
    const auto target = forwardKinematics(otherBranch).back();

    // The shoulder and positive internal angles keep the tool above this
    // target throughout the allowed branch. Flipping q[1] is within the raw
    // joint range but would cross the forbidden straight configuration.
    const auto blocked = planJointPath2D(arm, limits, target);
    require(!blocked.found() && blocked.failure == PlanningFailure2D::IKSearchExhausted,
            "A valid pose on the disconnected branch must not qualify as an IK goal");
    const auto admissible = planJointPath2D(otherBranch, limits, target);
    require(admissible.found(), "The same Cartesian goal is valid on the other branch");

    auto enabled = limits;
    enabled[1].allowStraightPassage = true;
    const auto crossing = planJointPath2D(arm, enabled, target);
    require(crossing.found() && crossing.waypoints.back()[1] < -0.14,
            "Redundant IK must find the other branch when its elbow may pass straight");
}

void checkStraightPassage() {
    constexpr std::array<Joint2D, 2> start{{{1.25, 0.0, 0.0, 0.03}, {1.0, -0.7, 0.0, 0.025}}};
    std::array<JointLimits2D, 2> limits{{{-0.08, 0.08, 1.3, 4.0}, {-1.1, 1.1, 1.0, 2.7}}};
    auto goal = start;
    goal[1].angle = 0.7;
    const auto target = forwardKinematics(goal).back();
    MotionSettings2D settings;
    settings.obstacleClearance = 0.025;
    require(!planJointPath2D(start, limits, target, settings).found(),
            "The default elbow must stay in its starting branch even with broad limits");
    limits[1].allowStraightPassage = true;
    const auto plan = planJointPath2D(start, limits, target, settings);
    require(plan.found() && plan.waypoints.back()[1] > 0.6 && plan.trajectoryDuration > 0.0,
            "A straight-capable elbow must plan the reachable opposite-branch pose");

    const auto straight = planJointPath2D(start, limits, {2.25, 0.0}, settings);
    require(straight.found() && std::abs(straight.waypoints.back()[1]) < 1e-8,
            "The planner must be able to end in the exact straight pose");
    auto straightPose = start;
    straightPose[1].angle = 0.0;
    require(planJointPath2D(straightPose, limits, target, settings).found(),
            "Planning must be possible from rest at the branch boundary");

    constexpr double dt = 1.0 / 60.0;
    auto pose = start;
    PlannedMotion2D follower;
    follower.usePlan(plan, target);
    std::array<double, 2> previousAcceleration{};
    bool reached = false;
    for (int frame = 0; frame < 600 && !reached; ++frame) {
        const auto previous = pose;
        const auto status = follower.advance(pose, limits, dt, settings);
        require(!status.blocked, "Certified joint-space motion must execute across zero");
        for (std::size_t j = 0; j < pose.size(); ++j) {
            const double acceleration = (pose[j].angularVelocity - previous[j].angularVelocity) / dt;
            require(pose[j].angle >= limits[j].minAngle && pose[j].angle <= limits[j].maxAngle &&
                    std::abs(pose[j].angularVelocity) <= limits[j].maxAngularSpeed + 1e-8 &&
                    std::abs(acceleration) <= limits[j].maxAngularAcceleration + 1e-7 &&
                    std::abs(acceleration - previousAcceleration[j]) <= settings.maxAngularJerk * dt + 1e-7,
                    "Branch passage must respect joint, speed, acceleration and jerk limits");
            previousAcceleration[j] = acceleration;
        }
        reached = status.reached;
    }
    require(reached && pose[1].angle > 0.6 &&
            (forwardKinematics(pose).back() - target).length() <= settings.positionTolerance,
            "The follower must finish on the other side at the requested tool position");

    // At zero elbow angle the arm reaches the circle for every permitted
    // shoulder angle. Both endpoint shapes still fit on opposite sides.
    const std::array<Obstacle2D, 1> scene{Circle2D{{2.05, 0.0}, 0.22}};
    const auto radii = linkRadii2D(start);
    require(!hasObstacleCollision(forwardKinematics(start), scene, settings.obstacleClearance, radii) &&
            !hasObstacleCollision(forwardKinematics(goal), scene, settings.obstacleClearance, radii),
            "The blocked passage fixture must have clear endpoints");
    const auto blocked = planJointPath2D(start, limits, target, settings, scene);
    require(!blocked.found() && blocked.failure == PlanningFailure2D::PathSearchExhausted,
            "Enabling straight passage must not authorize crossing an obstacle");

    pose = start;
    follower.usePlan(plan, target);
    for (int frame = 0; frame < 600; ++frame) {
        const auto previous = pose;
        if (follower.advance(pose, limits, dt, settings, scene).blocked) {
            require(follower.failureReason() == PlanningFailure2D::UnsafeMotionStep &&
                    pose[0].angle == previous[0].angle && pose[1].angle == previous[1].angle &&
                    pose[1].angle < 0.0, "A blocked passage must stop before changing the pose");
            return;
        }
    }
    throw std::runtime_error("A previously clear route must be stopped at the blocked passage");
}

void checkSearchDiagnostics() {
    constexpr std::array<Joint2D, 3> arm{{{1.25, -0.3}, {0.75, -0.7}, {1.1, 0.8}}};
    constexpr std::array<JointLimits2D, 3> limits{{
        {-0.8, 0.8, 2, 6}, {-0.701, -0.699, 2, 6}, {0.799, 0.801, 2, 6}
    }};
    auto goal = arm;
    goal[0].angle = 0.35;
    const auto goalPoints = forwardKinematics(goal);
    const auto target = goalPoints.back();
    const auto firstLink = goalPoints[1] * 0.64;
    const std::array<Obstacle2D, 1> goalScene{Circle2D{firstLink, 0.03}};
    const std::array<Obstacle2D, 1> routeScene{Circle2D{{0.8, 0.0}, 0.03}};
    MotionSettings2D settings;
    settings.obstacleClearance = 0.04;
    require(planJointPath2D(arm, limits, target, settings).found(),
            "The test target must be reachable with the narrow joint ranges");
    require(!pointHitsObstacle(target, goalScene.front(), settings.obstacleClearance) &&
            hasObstacleCollision(goalPoints, goalScene, settings.obstacleClearance),
            "The obstacle must block the goal arm pose while keeping the tool point clear");
    const auto colliding = planJointPath2D(arm, limits, target, settings, goalScene);
    require(!colliding.found() && colliding.failure == PlanningFailure2D::IKGoalsInCollision,
            "Reached but colliding IK poses need a distinct failure reason");

    require(!hasObstacleCollision(goalPoints, routeScene, settings.obstacleClearance),
            "The route barrier must leave the reference goal pose clear");
    const auto noRoute = planJointPath2D(arm, limits, target, settings, routeScene);
    require(!noRoute.found() && noRoute.failure == PlanningFailure2D::PathSearchExhausted,
            "A collision-free goal with no certified route must report a path search failure");
}

} // namespace

int main() {
    try {
        checkPreferredRrtSamples();
        checkSharedRrtBudget();
        checkRedundantDetour();
        checkJointLimitDetour();
        checkOtherBranchIsNotReachable();
        checkStraightPassage();
        checkSearchDiagnostics();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
