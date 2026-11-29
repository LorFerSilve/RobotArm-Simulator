#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/PathPlanning2D.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace robotics::kinematics;
using robotics::geometry::Circle2D;
using robotics::geometry::Obstacle2D;
using robotics::math::Vec2;

constexpr double pi = std::numbers::pi;
constexpr double dt = 1.0 / 60.0;
constexpr std::array<JointLimits2D, 3> limits{{
    {-2.0 * pi, 2.0 * pi, 2.0, 6.0}, {-2.59, -0.16, 2.0, 6.0}, {0.16, 2.59, 2.0, 6.0}
}};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkToolFrame() {
    const std::array<Vec2, 2> vertical{{{2.0, 1.0}, {2.0, 2.0}}};
    const auto frame = toolFrame2D(vertical);
    require((frame.toWorld({0.25, 0.5}) - Vec2{1.5, 2.25}).length() < 1e-12,
            "The tool frame must use the terminal link and a counterclockwise local y-axis");
    require(std::abs(toolAngleError2D(-pi + 0.01, pi - 0.01) - 0.02) < 1e-12,
            "Angles across the pi seam must use the short angular difference");

    TargetObject2D object;
    object.shape = TargetShape2D::Rectangle;
    object.halfWidth = 0.18;
    object.halfHeight = 0.1;
    const ToolTask2D task{pi / 4.0, 0.25};
    const auto goal = resolveToolGoal2D({1.5, 0.75}, task, object);
    require((goal.frame.position - Vec2{1.4, 0.65}).length() < 1e-12 &&
            (goal.frame.position - goal.standOff() - goal.frame.forward() * 0.25).length() < 1e-12,
            "An angled approach must intersect the near box face and preserve stand-off distance");
}

void checkPoseGoal() {
    std::array<Joint2D, 3> arm{{{1.25, 0.3}, {0.75, -0.7}, {1.1, 0.8}}};
    const auto start = toolFrame2D(forwardKinematics(arm));
    const auto target = start.position;
    MotionSettings2D settings;
    settings.toolTask = ToolTask2D{start.angle + 0.15 + 2.0 * pi};

    const auto positionPlan = planJointPath2D(arm, limits, target);
    require(positionPlan.waypoints.size() == 1, "The fixture starts exactly at the position goal");
    const auto directedPlan = planJointPath2D(arm, limits, target, settings);
    require(directedPlan.waypoints.size() > 1 && directedPlan.toolGoal &&
            directedPlan.terminalError <= settings.positionTolerance &&
            directedPlan.terminalOrientationError <= settings.toolTask->angleTolerance,
            "A pose goal at the current position must still correct the heading");

    PlannedMotion2D follower;
    auto stationary = positionPlan;
    stationary.toolGoal = directedPlan.toolGoal;
    follower.usePlan(stationary, target);
    require(!follower.advance(arm, limits, dt, settings).reached,
            "Correct position alone must never complete a pose request");
    follower.usePlan(directedPlan, target);
    bool reached = false;
    for (int frame = 0; frame < 1800; ++frame) {
        const auto state = follower.advance(arm, limits, dt, settings);
        require(!state.blocked, "The reachable pose must execute safely");
        if (state.reached) {
            require(state.positionError <= settings.positionTolerance &&
                    state.orientationError <= settings.toolTask->angleTolerance,
                    "The follower must attain both the requested position and wrapped heading");
            reached = true;
            break;
        }
    }
    require(reached, "The pose motion must reach its goal");

    const auto unsupported = planJointPath2D(std::span(arm).first(2),
        std::span(limits).first(2), {1.0, 0.0}, settings);
    require(!unsupported.found() && unsupported.failure == PlanningFailure2D::ToolPoseNeedsThreeJoints,
            "Two joints must report an unsupported pose task explicitly");
}

void checkSurfaceApproach(TargetShape2D shape) {
    const std::array<Joint2D, 3> start{{{1.25, 0.65}, {0.75, -1.7}, {1.1, 1.0}}};
    const std::array<Joint2D, 3> contact{{{1.25, 0.55}, {0.75, -1.2}, {1.1, 0.65}}};
    const auto surface = toolFrame2D(forwardKinematics(contact)).position;
    const Vec2 center = surface + Vec2{0.12, 0.0};
    MotionSettings2D settings;
    settings.obstacleClearance = 0.02;
    auto& object = settings.targetObject.emplace();
    object.shape = shape;
    object.radius = object.halfWidth = 0.12;
    object.clearance = 0.01;
    settings.toolTask = ToolTask2D{0.0, 0.32};

    auto arm = start;
    const auto plan = planJointPath2D(arm, limits, center, settings);
    if (!plan.found())
        std::cerr << "Approach result: " << planningFailureMessage(plan.failure) << '\n';
    require(plan.found() && plan.toolGoal && plan.approachStart > 0 &&
            plan.approachStart + 1 < plan.waypoints.size() && plan.trajectoryDuration > 0.0,
            "The approach must include both transit and a final directed leg");
    const auto& goal = *plan.toolGoal;
    require((goal.frame.position - surface).length() < 1e-12,
            "The contact origin must lie on the near surface, separate from the body centre");
    auto fullyProtected = object;
    fullyProtected.toolLength = 0.0;
    const double approachTime = plan.trajectoryDuration *
        (plan.pathDistances[plan.approachStart] / plan.pathDistances.back());

    PlannedMotion2D follower;
    follower.usePlan(plan, center);
    bool reached = false;
    bool sawApproach = false;
    for (int frame = 1; frame <= 2500; ++frame) {
        const auto status = follower.advance(arm, limits, dt, settings);
        const auto points = forwardKinematics(arm);
        require(!status.blocked && !hasSelfCollision(points, settings.linkClearance) &&
                targetApproachClear(points, center, object),
                "No executed pose may violate arm or target-shaft clearance");
        if (frame * dt < approachTime - 1e-9) {
            require(targetApproachClear(points, center, fullyProtected),
                    "Even the tool must stay clear of the object during transit");
        } else {
            const auto pose = toolFrame2D(points);
            require(std::abs(pose.position.y - surface.y) <= settings.positionTolerance &&
                    std::abs(toolAngleError2D(goal.frame.angle, pose.angle)) <= goal.angleTolerance,
                    "The final leg must stay in the approach corridor with the specified heading");
            sawApproach = true;
        }
        if (status.reached) { reached = true; break; }
    }
    require(reached && sawApproach && (forwardKinematics(arm).back() - surface).length() <=
                                      settings.positionTolerance,
            "An approach must finish at the surface within tolerance");

    const std::array<Obstacle2D, 1> obstacle{Circle2D{surface - Vec2{0.12, 0.0}, 0.018}};
    const auto blocked = planJointPath2D(start, limits, center, settings, obstacle);
    require(!blocked.found() && blocked.failure == PlanningFailure2D::ApproachBlocked,
            "A scene obstacle interrupting the approach must prevent a completed plan");
}
} // namespace

int main() {
    try {
        checkToolFrame();
        checkPoseGoal();
        checkSurfaceApproach(TargetShape2D::Circle);
        checkSurfaceApproach(TargetShape2D::Rectangle);
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
