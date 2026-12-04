#include "DemoCamera3D.hpp"
#include "DemoMotion3D.hpp"
#include "DemoScene3D.hpp"
#include "robotics/kinematics/JointTrajectory3D.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <stdexcept>

namespace {

using robotarm::demo::DemoCamera3D;
using robotarm::demo::DemoMotion3D;
using robotarm::demo::DemoScene3D;
using robotarm::demo::cameraClimbInput;
using robotarm::demo::goalOnPlane;
using robotics::kinematics::IKSettings3D;
using robotics::kinematics::JointTrajectory3D;
using robotics::kinematics::PlanningFailure3D;
using robotics::kinematics::armClear3D;
using robotics::kinematics::forwardKinematics3D;
using robotics::kinematics::sweptArmClear3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkCamera() {
    constexpr double tolerance = 1e-10;
    DemoCamera3D camera;
    camera.focus();
    const auto initialPosition = camera.position;
    const auto initialDirection = camera.forward();
    const auto right = initialDirection.cross(DemoCamera3D::up).normalized();
    const auto towardScene = (Vec3{0.89, 0.0, 0.76} - initialPosition).normalized();
    require((initialDirection - towardScene).length() < tolerance,
            "Focus must aim the camera at the demo scene");

    camera.move(1.0, 0.0, 0.0, 0.5);
    require((camera.position - initialPosition - initialDirection * 1.3).length() < tolerance,
            "Forward input must follow the viewing direction");
    camera.move(-1.0, 0.0, 0.0, 0.5);
    require((camera.position - initialPosition).length() < tolerance,
            "Backward input must reverse forward movement");
    camera.move(0.0, -1.0, 0.0, 0.5);
    require((camera.position - initialPosition + right * 1.3).length() < tolerance,
            "Strafing left must stay level and perpendicular to the view");
    camera.move(0.0, 1.0, 0.0, 0.5);
    const int climb = cameraClimbInput(true, false, false);
    require(climb == 1 && cameraClimbInput(false, true, false) == climb,
            "Space and the primary climb key must move upward at the same speed");
    require(cameraClimbInput(true, true, false) == climb && cameraClimbInput(true, true, true) == 0,
            "Both climb keys must count as one input and cancel an opposing input");
    camera.move(0.0, 0.0, climb, 0.5);
    require((camera.position - initialPosition - DemoCamera3D::up * 1.3).length() < tolerance,
            "Climbing must follow world up even with the camera pitched down");
    camera.move(0.0, 0.0, cameraClimbInput(false, false, true), 0.5);
    require((camera.position - initialPosition).length() < tolerance,
            "Descending must reverse climbing");
    camera.move(1.0, 1.0, 1.0, 0.5);
    require(std::abs((camera.position - initialPosition).length() - 1.3) < tolerance,
            "Combined movement must keep the same camera speed");

    camera.look(60.0, -35.0);
    require(camera.forward().dot(right) > 0.0 && camera.forward().z > initialDirection.z,
            "Moving the mouse right and up must turn the view right and up");
    camera.look(0.0, 10000.0);
    require(camera.forward().z > -1.0 && camera.forward().z < -0.99,
            "Pitch must stop before the view aligns with world up");
    camera.focus();
    require((camera.position - initialPosition).length() < tolerance &&
            (camera.forward() - initialDirection).length() < tolerance,
            "Focus must restore the starting position and view");
}

void checkHingeKinematics(const DemoScene3D& scene, const std::array<double, 3>& angles) {
    constexpr double tolerance = 1e-10;
    constexpr double turn = 0.15;
    const auto pose = scene.poseAt(angles);
    const auto initial = forwardKinematics3D(pose);
    const Vec3 pitchAxis{-std::sin(angles[0]), std::cos(angles[0]), 0.0};
    const std::array axes{Vec3{0.0, 0.0, 1.0}, pitchAxis, pitchAxis};

    for (std::size_t joint = 0; joint < pose.size(); ++joint) {
        require((initial[joint].applyDirection(pose[joint].axis) - axes[joint]).length() < tolerance,
                "Only the base may yaw; the shoulder and elbow must pitch in one plane");
        auto adjusted = angles;
        adjusted[joint] += turn;
        require(adjusted[joint] <= scene.limits[joint].maxAngle,
                "Each demo joint must have independent travel from the starting pose");
        const auto moved = forwardKinematics3D(scene.poseAt(adjusted));
        const auto pivot = initial[joint].translation();
        const auto rotation = Transform3D::fromAxisAngle(axes[joint], turn);
        for (std::size_t frame = 0; frame < initial.size(); ++frame) {
            const auto before = initial[frame].translation();
            const auto expected = frame <= joint ? before : pivot + rotation.applyDirection(before - pivot);
            require((moved[frame].translation() - expected).length() < tolerance,
                    "Turning one hinge must rotate its downstream links about that axis");
        }
    }
}

void checkGoalPlacement() {
    constexpr Vec3 origin{1.0, -3.0, 3.0};
    constexpr Vec3 ray{0.25, 0.5, -1.0};
    const auto picked = goalOnPlane(origin, ray, 1.0);
    require(picked && (*picked - Vec3{1.5, -2.0, 1.0}).length() < 1e-10,
            "Clicking the scene must choose the ray intersection at the selected height");
    const auto lower = goalOnPlane(origin, ray, 0.5);
    require(lower && (*lower - Vec3{1.625, -1.75, 0.5}).length() < 1e-10,
            "Picking at a new height must use the same camera ray");
    require(!goalOnPlane(origin, {0.0, 1.0, 0.0}, 1.0) &&
            !goalOnPlane(origin, ray * -1.0, 1.0) &&
            !goalOnPlane({7.0, 0.0, 2.0}, {0.0, 0.0, -1.0}, 1.0),
            "Parallel, backward and off-scene intersections must not select a goal");
}

void checkDemo() {
    const DemoScene3D scene;
    const auto start = scene.startAngles();
    constexpr double positionTolerance = IKSettings3D{}.positionTolerance;
    checkHingeKinematics(scene, start);
    require(std::abs(scene.goal[2] - start[2]) > 0.2, "The route must visibly articulate the elbow");
    require(armClear3D(scene.start, scene.collision) &&
            armClear3D(scene.poseAt(scene.goal), scene.collision),
            "The demo endpoints must be clear");
    require(!sweptArmClear3D(scene.start, start, scene.goal, scene.collision),
            "The visible obstacle must block the direct route");
    const auto target = scene.tipAt(scene.goal);
    const auto plan = scene.planFrom(start, target);
    require(plan.found() && plan.waypoints.size() > 2, "The demo must have a detour");
    for (std::size_t i = 1; i < plan.waypoints.size(); ++i)
        require(sweptArmClear3D(scene.start, plan.waypoints[i - 1], plan.waypoints[i], scene.collision),
                "The planner must certify each whole trajectory edge");
    const JointTrajectory3D trajectory(plan, scene.limits);
    std::array<double, 3> settled{}, angles{}, speeds{}, accelerations{};
    trajectory.sample(trajectory.duration(), settled, speeds, accelerations);
    require(speeds == std::array<double, 3>{} && accelerations == std::array<double, 3>{},
            "The demo arm must finish at rest before it can plan again");
    trajectory.sample(0.0, angles);
    require(trajectory.duration() > 0.0 && angles == start &&
            (scene.tipAt(settled) - target).length() <= positionTolerance,
            "The trajectory must start at the current angles and finish at the spatial goal");
    bool movedAboveGoal = false;
    for (int i = 0; i <= 160; ++i) {
        trajectory.sample(trajectory.duration() * (i / 160.0), angles, speeds, accelerations);
        const auto pose = scene.poseAt(angles);
        require(armClear3D(pose, scene.collision), "Every timed sample must clear the sphere");
        for (std::size_t j = 0; j < angles.size(); ++j)
            require(angles[j] >= scene.limits[j].minAngle && angles[j] <= scene.limits[j].maxAngle &&
                    std::abs(speeds[j]) <= scene.limits[j].maxAngularSpeed &&
                    std::abs(accelerations[j]) <= scene.limits[j].maxAngularAcceleration,
                    "Timed motion must respect each demo joint's position, speed and acceleration limits");
        movedAboveGoal = movedAboveGoal ||
            forwardKinematics3D(pose).back().translation().z > target.z + 0.2;
    }
    require(movedAboveGoal, "The trajectory must keep the spatial detour");

    const auto nextTarget = scene.tipAt({1.05, -0.68, 0.68});
    const auto nextPlan = scene.planFrom(settled, nextTarget);
    require(nextPlan.found(), "The stopped demo arm must be able to plan to a second position");
    const JointTrajectory3D next(nextPlan, scene.limits);
    std::array<double, 3> nextStart{}, nextEnd{};
    next.sample(0.0, nextStart);
    next.sample(next.duration(), nextEnd);
    require(nextStart == settled && (scene.tipAt(settled) - nextTarget).length() > 0.1 &&
            (scene.tipAt(nextEnd) - nextTarget).length() <= positionTolerance,
            "A new goal must start from the previous route's endpoint and reach the new position");
    for (std::size_t i = 1; i < nextPlan.waypoints.size(); ++i)
        require(sweptArmClear3D(scene.poseAt(settled), nextPlan.waypoints[i - 1],
                               nextPlan.waypoints[i], scene.collision),
                "Replanning from the settled arm must certify every whole edge");

    const auto unreachable = scene.planFrom(settled, {0.0, 0.0, DemoScene3D::maxGoalHeight});
    require(!unreachable.found(), "An unreachable position must produce no playable path");
}

void checkRetarget() {
    const DemoScene3D scene;
    const auto start = scene.startAngles();
    const auto target = scene.tipAt(scene.goal);
    const auto home = scene.tipAt(start);
    DemoMotion3D motion(start, target);
    motion.startOrReplay();
    const auto first = motion.takePlanRequest();
    require(first && first->start == start && (first->target - target).length() == 0.0,
            "The initial plan must use the settled starting pose and current goal");
    const auto plan = scene.planFrom(first->start, first->target);
    require(plan.found() && motion.finishPlanning(), "The current demo plan must be available to execute");
    const JointTrajectory3D route(plan, scene.limits);
    require(route.waypointTimes().size() > 2, "Retargeting must interrupt a multi-edge detour");
    const double stopTime = route.waypointTimes()[1];
    const double firstTick = stopTime / 4.0;
    motion.useTrajectory(route);
    motion.advance(firstTick);
    const auto movingPose = motion.angles();
    std::array<double, 3> expected{}, speeds{}, accelerations{};
    route.sample(firstTick, expected, speeds, accelerations);
    require(motion.moving() && expected == movingPose && speeds != std::array<double, 3>{} &&
            accelerations != std::array<double, 3>{}, "Retargeting must begin during bounded motion");

    const auto intermediateGoal = scene.tipAt({1.05, -0.68, 0.68});
    require(motion.selectTarget(intermediateGoal) && motion.stopping() && motion.angles() == movingPose &&
            !motion.takePlanRequest(), "A changed goal must preserve the pose and wait for rest");
    motion.advance(firstTick);
    route.sample(2.0 * firstTick, expected);
    require(motion.angles() == expected && armClear3D(scene.poseAt(expected), scene.collision),
            "The stop must continue along the original timed edge");
    require(motion.selectTarget(home) && !motion.takePlanRequest(),
            "A second goal during the stop must supersede the first goal");
    motion.advance(route.duration());
    route.sample(stopTime, expected, speeds, accelerations);
    require(!motion.moving() && !motion.stopping() && motion.angles() == expected &&
            speeds == std::array<double, 3>{} && accelerations == std::array<double, 3>{},
            "Even an oversized tick must stop at the exact next waypoint with zero speed and acceleration");
    const auto held = expected;

    const auto replacement = motion.takePlanRequest();
    require(replacement && replacement->start == held && (replacement->target - home).length() == 0.0,
            "The next request must use the actual stopped pose and the latest goal");
    const auto stalePlan = scene.planFrom(replacement->start, replacement->target);
    require(stalePlan.found(), "The old worker result must be a usable path before it is superseded");
    constexpr Vec3 unreachable{0.0, 0.0, DemoScene3D::maxGoalHeight};
    require(motion.selectTarget(unreachable) && !motion.takePlanRequest() && !motion.finishPlanning(),
            "An in-flight result must be discarded when a newer goal is queued");

    const auto blockedRequest = motion.takePlanRequest();
    require(blockedRequest && blockedRequest->start == held &&
            (blockedRequest->target - unreachable).length() == 0.0,
            "Cancelling a superseded request must preserve the stopped pose and newest goal");
    const auto blocked = scene.planFrom(blockedRequest->start, blockedRequest->target);
    require(!blocked.found() && motion.finishPlanning(), "The newest unreachable goal must report a failure");
    motion.advance(route.duration());
    require(motion.angles() == held && !motion.moving() && !motion.progress() && !motion.takePlanRequest(),
            "A failed replacement must hold the stopped pose and discard the old replay");

    require(motion.selectTarget(home) && !motion.takePlanRequest(),
            "A stationary edit must still wait for Plan path");
    motion.startOrReplay();
    const auto recovery = motion.takePlanRequest();
    require(recovery && recovery->start == held, "Retrying after failure must plan from the held pose");
    const auto recoveryPlan = scene.planFrom(recovery->start, recovery->target);
    require(recoveryPlan.found() && motion.finishPlanning(), "A valid goal must recover after failure");
    const JointTrajectory3D recoveryRoute(recoveryPlan, scene.limits);
    motion.useTrajectory(recoveryRoute);
    motion.advance(recoveryRoute.duration());
    require(!motion.moving() && motion.progress() == 1.0 &&
            (scene.tipAt(motion.angles()) - home).length() <= IKSettings3D{}.positionTolerance,
            "The replacement trajectory must reach the new goal from rest");

    DemoMotion3D atWaypoint(start, target);
    atWaypoint.useTrajectory(route);
    atWaypoint.advance(stopTime);
    require(atWaypoint.selectTarget(home), "The goal must change at an exact waypoint");
    atWaypoint.advance(firstTick);
    require(atWaypoint.angles() == held && atWaypoint.takePlanRequest(),
            "A retarget at an existing stop must not enter the next edge");
}

void requirePositionRoute(const DemoScene3D& scene, const std::array<double, 3>& start, Vec3 target) {
    const auto plan = scene.planFrom(start, target);
    require(plan.found(), "The demo must plan to each target with an independently verified route");
    const JointTrajectory3D trajectory(plan, scene.limits);
    std::array<double, 3> sample{};
    trajectory.sample(0.0, sample);
    require(sample == start, "The route must begin at the supplied arm pose");
    trajectory.sample(trajectory.duration(), sample);
    require((scene.tipAt(sample) - target).length() <= IKSettings3D{}.positionTolerance,
            "Each accepted route must reach the requested position");
    for (std::size_t i = 1; i < plan.waypoints.size(); ++i)
        require(sweptArmClear3D(scene.start, plan.waypoints[i - 1], plan.waypoints[i], scene.collision),
                "Every executed edge must clear the sphere, the floor and the arm itself");
}

void checkWorkspace() {
    const DemoScene3D scene;
    const auto start = scene.startAngles();
    for (const Vec3 target : {Vec3{1.0, 0.8, 1.15}, Vec3{-1.7, 0.0, 1.15}, Vec3{0.0, -0.6, 1.15},
                             Vec3{1.35, -0.65, 0.24}, Vec3{0.0, 0.0, 1.98}})
        requirePositionRoute(scene, start, target);

    // Generate tool positions from joint-angle witnesses across the limits and
    // keep the ones with a proven direct edge from the start.
    int witnessed = 0;
    const std::array elbows{-2.35, -1.65, -0.8, -0.02, 0.0, 0.02, 0.8, 1.65, 2.35};
    for (int yaw = 0; yaw <= 8; ++yaw) {
        for (int pitch = 0; pitch <= 8; ++pitch) {
            const double yawAngle = std::lerp(scene.limits[0].minAngle, scene.limits[0].maxAngle, yaw / 8.0);
            const double pitchAngle = std::lerp(scene.limits[1].minAngle, scene.limits[1].maxAngle, pitch / 8.0);
            for (const double elbow : elbows) {
                const std::array pose{yawAngle, pitchAngle, elbow};
                if (!sweptArmClear3D(scene.start, start, pose, scene.collision)) continue;
                ++witnessed;
                requirePositionRoute(scene, start, scene.tipAt(pose));
            }
        }
    }
    require(witnessed >= 350, "The workspace regression must cover hundreds of clear reachable positions");

    require(scene.planFrom(start, {0.0, 0.0, 2.8}).failure == PlanningFailure3D::PositionOutOfReach &&
            scene.planFrom(start, {0.45, 0.0, 0.52}).failure == PlanningFailure3D::PositionOutOfReach,
            "A goal beyond the link lengths or inside the elbow's inner workspace must report out of reach");
    require(scene.planFrom(start, {1.38, 0.0, 0.83}).failure == PlanningFailure3D::GoalInCollision &&
            scene.planFrom(start, {1.30, -0.75, 0.02}).failure == PlanningFailure3D::GoalInCollision,
            "A reachable position inside the sphere or floor clearance must report a blocked pose");
}

void checkAlternateElbow() {
    DemoScene3D scene;
    const auto start = scene.startAngles();
    const std::array first{-1.6, -0.75, 1.0};
    const double length1 = scene.start[1].linkAtZero.translation().x;
    const double length2 = scene.start[2].linkAtZero.translation().x;
    const double shoulderOffset = std::atan2(length2 * std::sin(first[2]), length1 + length2 * std::cos(first[2]));
    const std::array alternate{first[0], first[1] + 2.0 * shoulderOffset, -first[2]};
    const auto target = scene.tipAt(first);
    const auto blockedElbow = forwardKinematics3D(scene.poseAt(first))[2].translation();
    scene.collision.obstacles.push_back(robotics::geometry::Sphere3D{blockedElbow, 0.06});
    require(!armClear3D(scene.poseAt(first), scene.collision) &&
            (target - scene.tipAt(alternate)).length() < 1e-10 &&
            sweptArmClear3D(scene.start, start, alternate, scene.collision),
            "The fixture needs one blocked elbow and a certified route to the same point with the other elbow");
    requirePositionRoute(scene, start, target);
}

} // namespace

int main() {
    try {
        checkCamera();
        checkGoalPlacement();
        checkDemo();
        checkRetarget();
        checkWorkspace();
        checkAlternateElbow();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
