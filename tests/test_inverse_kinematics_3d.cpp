#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/InverseKinematics3D.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

namespace {

using robotics::kinematics::IKResult3D;
using robotics::kinematics::IKSettings3D;
using robotics::kinematics::IKStatus3D;
using robotics::kinematics::Joint3D;
using robotics::kinematics::forwardKinematics3D;
using robotics::kinematics::solvePoseIK3D;
using robotics::kinematics::solvePositionIK3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Vec3 xAxis{1.0, 0.0, 0.0};
constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};
constexpr double pi = std::numbers::pi;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void requireInvalid(const auto& operation, const char* message) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(message);
}

void checkPoseResult(const IKResult3D& result, std::span<const Joint3D> seed,
                     const Transform3D& target, const Transform3D& base,
                     const IKSettings3D& settings) {
    if (!result.reached()) {
        std::cerr << "IK errors after " << result.iterations << " iterations "
                  << result.positionError << " m and " << result.orientationError << " rad\n";
        throw std::runtime_error("The reachable pose must converge from the supplied seed");
    }
    require(result.angles.size() == seed.size(), "A result must contain one angle per joint");
    require(result.positionError <= settings.positionTolerance &&
            result.orientationError <= settings.orientationTolerance, "A pose must meet both tolerances");
    std::vector<Joint3D> solved(seed.begin(), seed.end());
    for (std::size_t i = 0; i < solved.size(); ++i) solved[i].angle = result.angles[i];
    const auto tool = forwardKinematics3D(solved, base).back();
    const double positionError = (tool.translation() - target.translation()).length();
    require(positionError <= settings.positionTolerance &&
            std::abs(positionError - result.positionError) < 1e-12,
            "Returned angles must reconstruct the reported position");
    for (const auto direction : {xAxis, yAxis, zAxis}) {
        require((tool.applyDirection(direction) - target.applyDirection(direction)).length() <=
                settings.orientationTolerance, "Returned angles must reconstruct the target axes");
    }
}

void checkPoseSolve() {
    const auto base = Transform3D::fromTranslation({0.2, 0.3, -0.1}) *
                      Transform3D::fromAxisAngle({1.0, -2.0, 0.5}, 0.4);
    const std::array seed{
        Joint3D{zAxis, 0.25, Transform3D::fromTranslation({0.0, 0.0, 0.4})},
        Joint3D{yAxis, -0.65, Transform3D::fromTranslation({0.5, 0.0, 0.0})},
        Joint3D{yAxis, 0.85, Transform3D::fromTranslation({0.37, 0.0, 0.0})},
        Joint3D{xAxis, 0.2, Transform3D::fromTranslation({0.07, 0.0, 0.0})},
        Joint3D{yAxis, -0.25},
        Joint3D{xAxis, 0.25, Transform3D::fromTranslation({0.16, 0.02, 0.03})}
    };
    auto goalArm = seed;
    constexpr std::array goalAngles{0.6, -0.9, 1.3, -0.2, -0.55, 0.65};
    for (std::size_t i = 0; i < goalArm.size(); ++i) goalArm[i].angle = goalAngles[i];
    const auto goal = forwardKinematics3D(goalArm, base).back();

    IKSettings3D settings;
    settings.positionTolerance = 1e-7;
    settings.orientationTolerance = 1e-7;
    settings.orientationWeight = 0.3;
    const auto result = solvePoseIK3D(seed, goal, settings, base);
    require(result.iterations > 0 && result.iterations <= settings.maxIterations,
            "The changed pose must be solved within the requested budget");
    checkPoseResult(result, seed, goal, base, settings);

    const auto alreadyThere = solvePoseIK3D(goalArm, goal, settings, base);
    require(alreadyThere.reached() && alreadyThere.iterations == 0,
            "The target pose must be recognized at the starting configuration");
    for (std::size_t i = 0; i < goalArm.size(); ++i)
        require(alreadyThere.angles[i] == goalAngles[i], "An already reached pose must preserve the seed");
}

void checkHalfTurnTarget() {
    const auto base = Transform3D::fromAxisAngle({1.0, 2.0, 0.0}, 0.5);
    const auto fixed = Transform3D::fromTranslation({0.0, 0.0, 0.4}) *
                       Transform3D::fromAxisAngle(xAxis, 0.15);
    const std::array seed{Joint3D{zAxis, 0.0, fixed}};
    const std::array goalArm{Joint3D{zAxis, pi, fixed}};
    const auto start = forwardKinematics3D(seed, base).back();
    const auto target = forwardKinematics3D(goalArm, base).back();
    require((start.translation() - target.translation()).length() < 1e-12,
            "The half-turn fixture must have identical tool positions");
    const auto positionOnly = solvePositionIK3D(seed, target.translation(), {}, base);
    require(positionOnly.reached() && positionOnly.iterations == 0,
            "A position-only target must accept the same tool point");

    IKSettings3D settings;
    settings.orientationTolerance = 1e-8;
    settings.damping = 1e-12;
    const auto result = solvePoseIK3D(seed, target, settings, base);
    require(result.iterations > 0, "A half-turn orientation must still require an update");
    checkPoseResult(result, seed, target, base, settings);
}

void checkPositionSolve() {
    const std::array seed{
        Joint3D{zAxis, 0.25},
        Joint3D{yAxis, -0.2, Transform3D::fromTranslation(xAxis)}
    };
    auto goalArm = seed;
    goalArm[0].angle = 0.6;
    goalArm[1].angle = -0.7;
    const auto target = forwardKinematics3D(goalArm).back().translation();
    IKSettings3D settings;
    settings.positionTolerance = 1e-8;
    const auto result = solvePositionIK3D(seed, target, settings);
    require(result.reached() && result.iterations > 0 && result.angles.size() == seed.size() &&
            result.orientationError == 0.0, "The rank-deficient spatial position solve must converge");
    for (std::size_t i = 0; i < goalArm.size(); ++i) goalArm[i].angle = result.angles[i];
    require((forwardKinematics3D(goalArm).back().translation() - target).length() <=
            settings.positionTolerance, "Position-only angles must reconstruct the target point");
}

void checkLargeWorkspace() {
    // The unscaled Jacobian's squared entries would overflow at this length.
    constexpr double length = 1e155;
    const std::array arm{Joint3D{zAxis, 0.0, Transform3D::fromTranslation({length, 0.0, 0.0})}};
    IKSettings3D settings;
    settings.positionTolerance = 1e-8 * length;
    const auto result = solvePositionIK3D(arm, {0.0, length, 0.0}, settings);
    require(result.reached() && result.angles.size() == 1 &&
            std::abs(result.angles[0] - pi / 2.0) < 1e-8,
            "Normal matrix scaling must preserve the solution at a large workspace scale");
}

void checkFailures() {
    const std::array arm{Joint3D{zAxis, 0.0, Transform3D::fromTranslation(xAxis)}};
    const auto blocked = solvePositionIK3D(arm, {2.0, 0.0, 0.0});
    require(blocked.status == IKStatus3D::Stalled && blocked.positionError == 1.0 &&
            blocked.angles.size() == 1 && blocked.angles.front() == 0.0,
            "A singular unreachable target must report a finite stalled result");
    const std::array wrist{Joint3D{}};
    const auto wrongAxis = solvePoseIK3D(wrist, Transform3D::fromAxisAngle(xAxis, pi / 2.0));
    require(wrongAxis.status == IKStatus3D::Stalled && wrongAxis.positionError == 0.0 &&
            std::abs(wrongAxis.orientationError - pi / 2.0) < 1e-12,
            "Alignment in position must preserve the failure of an impossible orientation");

    IKSettings3D settings;
    settings.maxIterations = 1;
    settings.maxJointStep = 0.02;
    const auto limited = solvePositionIK3D(arm, yAxis, settings);
    require(limited.status == IKStatus3D::IterationLimit && limited.iterations == 1 &&
            limited.angles.size() == 1 && limited.angles.front() > 0.0 &&
            limited.angles.front() <= settings.maxJointStep + 1e-12 &&
            limited.positionError < std::sqrt(2.0), "The bounded update must improve the best pose");
    requireInvalid([] { (void)solvePositionIK3D({}, {}); }, "An empty arm must be rejected");
    requireInvalid([&] {
        (void)solvePositionIK3D(arm, {0.0, std::numeric_limits<double>::quiet_NaN(), 0.0});
    }, "A non-finite target must be rejected");
    settings.damping = 0.0;
    requireInvalid([&] { (void)solvePositionIK3D(arm, yAxis, settings); },
                   "Nonpositive damping must be rejected");
}

} // namespace

int main() {
    try {
        checkPoseSolve();
        checkHalfTurnTarget();
        checkPositionSolve();
        checkLargeWorkspace();
        checkFailures();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
