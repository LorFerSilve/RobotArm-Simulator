#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/PlanningScenario2D.hpp"

#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <system_error>
#include <variant>

namespace {

namespace fs = std::filesystem;
using namespace robotics::kinematics;
using robotics::geometry::Box2D;
using robotics::geometry::Circle2D;
using robotics::math::Vec2;

constexpr double pi = std::numbers::pi;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool samePoint(Vec2 a, Vec2 b) {
    return a.x == b.x && a.y == b.y;
}

void checkToolCapture(const fs::path& path) {
    const std::array contact{Joint2D{1.25, 0.55}, Joint2D{0.75, -1.2}, Joint2D{1.1, 0.65}};
    const auto surface = forwardKinematics(contact).back();
    const PlanningScenario2D original{
        .joints = {{1.25, 0.65, 0.05, 0.015}, {0.75, -1.7, -0.07, 0.01},
                   {1.1, 1.0, 0.02, 0.012}},
        .limits = {{-2 * pi, 2 * pi, 1.7, 5.3}, {-2.59, -0.16, 1.6, 5.1},
                   {0.16, 2.59, 1.5, 5.0}},
        .target = surface + Vec2{0.12, 0.0},
        .settings = {
            .maxAngularSpeed = 1.8,
            .maxAngularAcceleration = 5.2,
            .jointClearance = 0.15,
            .linkClearance = 0.09,
            .foldClearance = 0.31,
            .targetClearance = 0.04,
            .obstacleClearance = 0.02,
            .positionTolerance = 0.0045,
            .maxAngularJerk = 110.0,
            .targetObject = TargetObject2D{TargetShape2D::Rectangle, 0.13, 0.12, 0.11, 0.01, 0.31},
            .toolTask = ToolTask2D{2 * pi, 0.32, 0.021}
        },
        .obstacles = {Circle2D{{-1.6, 2.1}, 0.18}, Box2D{{0.4, -2.0}, 0.19, 0.13}}
    };

    savePlanningScenario2D(path, original);
    const auto loaded = loadPlanningScenario2D(path);
    require(loaded.joints.size() == original.joints.size() &&
            loaded.limits.size() == original.limits.size(), "Joint and limit counts changed");
    for (std::size_t i = 0; i < original.joints.size(); ++i) {
        const auto& a = original.joints[i];
        const auto& b = loaded.joints[i];
        require(a.length == b.length && a.angle == b.angle &&
                a.angularVelocity == b.angularVelocity && a.linkRadius == b.linkRadius,
                "Starting joint state changed");
        const auto& sourceLimit = original.limits[i];
        const auto& loadedLimit = loaded.limits[i];
        require(sourceLimit.minAngle == loadedLimit.minAngle &&
                sourceLimit.maxAngle == loadedLimit.maxAngle &&
                sourceLimit.maxAngularSpeed == loadedLimit.maxAngularSpeed &&
                sourceLimit.maxAngularAcceleration == loadedLimit.maxAngularAcceleration,
                "Per-joint limits changed");
    }

    const auto& settings = original.settings;
    const auto& restored = loaded.settings;
    require(restored.maxAngularSpeed == settings.maxAngularSpeed &&
            restored.maxAngularAcceleration == settings.maxAngularAcceleration &&
            restored.jointClearance == settings.jointClearance &&
            restored.linkClearance == settings.linkClearance &&
            restored.foldClearance == settings.foldClearance &&
            restored.targetClearance == settings.targetClearance &&
            restored.obstacleClearance == settings.obstacleClearance &&
            restored.positionTolerance == settings.positionTolerance &&
            restored.maxAngularJerk == settings.maxAngularJerk, "Motion settings changed");
    require(samePoint(loaded.target, original.target) &&
            restored.targetObject && restored.toolTask, "Target or tool task lost");
    const auto& object = *restored.targetObject;
    const auto& source = *settings.targetObject;
    require(object.shape == source.shape && object.radius == source.radius &&
            object.halfWidth == source.halfWidth && object.halfHeight == source.halfHeight &&
            object.clearance == source.clearance && object.toolLength == source.toolLength,
            "Target geometry changed");
    const auto& task = *restored.toolTask;
    require(task.angle == settings.toolTask->angle &&
            task.approachDistance == settings.toolTask->approachDistance &&
            task.angleTolerance == settings.toolTask->angleTolerance, "Tool task changed");

    require(loaded.obstacles.size() == 2, "Scene obstacle count changed");
    const auto& circle = std::get<Circle2D>(loaded.obstacles[0]);
    const auto& box = std::get<Box2D>(loaded.obstacles[1]);
    require(samePoint(circle.center, {-1.6, 2.1}) && circle.radius == 0.18 &&
            samePoint(box.center, {0.4, -2.0}) && box.halfWidth == 0.19 && box.halfHeight == 0.13,
            "Obstacle geometry or order changed");

    const auto expected = planJointPath2D(original.joints, original.limits, original.target,
                                          original.settings, original.obstacles);
    const auto replayed = planJointPath2D(loaded);
    if (!expected.found()) std::cerr << planningFailureMessage(expected.failure) << '\n';
    require(expected.found() && expected.toolGoal && replayed.toolGoal &&
            replayed.failure == expected.failure && replayed.waypoints == expected.waypoints &&
            replayed.approachStart == expected.approachStart &&
            replayed.splineTangents == expected.splineTangents &&
            replayed.pathDistances == expected.pathDistances &&
            replayed.trajectoryDuration == expected.trajectoryDuration &&
            replayed.terminalError == expected.terminalError &&
            replayed.terminalOrientationError == expected.terminalOrientationError &&
            samePoint(replayed.toolGoal->frame.position, expected.toolGoal->frame.position),
            "Replanning the capture changed the tool approach");

    auto circleScenario = original;
    circleScenario.settings.targetObject->shape = TargetShape2D::Circle;
    savePlanningScenario2D(path, circleScenario);
    const auto circleCapture = loadPlanningScenario2D(path);
    require(circleCapture.settings.targetObject &&
            circleCapture.settings.targetObject->shape == TargetShape2D::Circle &&
            circleCapture.settings.targetObject->radius == source.radius,
            "Circle target shape changed");
}

void checkBlockedCapture(const fs::path& path) {
    PlanningScenario2D blocked{
        .joints = {{2.0, pi / 2.0}, {1.0, -pi / 2.0}},
        .limits = {{-2 * pi, 2 * pi, 2.0, 6.0}, {-pi + 0.56, -0.16, 2.0, 6.0}},
        .target = {1.5, 1.5},
        .obstacles = {Circle2D{{1.5, 1.5}, 0.25}}
    };
    savePlanningScenario2D(path, blocked);
    const auto loaded = loadPlanningScenario2D(path);
    require(!loaded.settings.targetObject && !loaded.settings.toolTask, "Position goal lost");
    require(!loaded.limits[0].allowStraightPassage && !loaded.limits[1].allowStraightPassage,
            "A legacy scenario must retain branch locking");
    const auto replayed = planJointPath2D(loaded);
    require(!replayed.found() && replayed.failure == PlanningFailure2D::GoalInObstacle,
            "Replanning must preserve a blocked-goal diagnosis");

    blocked.target.x = std::numeric_limits<double>::infinity();
    bool rejected = false;
    try {
        savePlanningScenario2D(path, blocked);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && samePoint(loadPlanningScenario2D(path).target, loaded.target),
            "A failed save replaced the previous capture");
}

void checkStraightPassageCapture(const fs::path& path) {
    PlanningScenario2D scenario{
        .joints = {{1.25, 0.0}, {1.0, -0.7}},
        .limits = {{-0.08, 0.08, 1.3, 4.0}, {-1.1, 1.1, 1.0, 2.7, true}}
    };
    auto goal = scenario.joints;
    goal[1].angle = 0.7;
    scenario.target = forwardKinematics(goal).back();
    savePlanningScenario2D(path, scenario);
    const auto loaded = loadPlanningScenario2D(path);
    require(!loaded.limits[0].allowStraightPassage && loaded.limits[1].allowStraightPassage,
            "The capture must retain which joint may pass through zero");
    const auto crossing = planJointPath2D(loaded);
    require(crossing.found() && crossing.waypoints.back()[1] > 0.6,
            "Replanning a capture must reproduce the permitted branch change");
}

void requireRejected(const fs::path& path, const std::string& content, const char* message) {
    {
        std::ofstream out(path);
        out << content;
        out.close();
        require(static_cast<bool>(out), "Could not write malformed scenario fixture");
    }
    try {
        (void)loadPlanningScenario2D(path);
    } catch (const std::runtime_error&) {
        return;
    }
    throw std::runtime_error(message);
}

void checkMalformed(const fs::path& path) {
    std::string good;
    {
        std::ifstream in(path);
        good.assign(std::istreambuf_iterator<char>(in), {});
    }
    requireRejected(path, "RARMPLAN2D 3" + good.substr(good.find('\n')),
                    "Unknown scenario version accepted");
    requireRejected(path, "RARMPLAN2D 1\nJOINTS 4294967295\n",
                    "Truncated scenario accepted");
    requireRejected(path, good + "EXTRA\n", "Unexpected trailing data accepted");
}

} // namespace

int main() {
    try {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto directory = fs::temp_directory_path() /
            ("robotarm-planning-scenario-test-" + std::to_string(stamp));
        const auto path = directory / "scenario.rarmplan";
        require(fs::create_directory(directory), "Could not create scenario test directory");
        try {
            checkToolCapture(path);
            checkStraightPassageCapture(path);
            checkBlockedCapture(path);
            checkMalformed(path);
        } catch (...) {
            std::error_code ignored;
            fs::remove(path, ignored);
            fs::remove(directory, ignored);
            throw;
        }
        fs::remove(path);
        require(fs::remove(directory), "A scenario save left temporary files");
        std::cout << "Planning scenario capture and replanning passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
