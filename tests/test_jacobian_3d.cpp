#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/Jacobian3D.hpp"

#include <array>
#include <cstddef>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {

using robotics::kinematics::Joint3D;
using robotics::kinematics::endEffectorJacobian3D;
using robotics::kinematics::forwardKinematics3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Vec3 xAxis{1.0, 0.0, 0.0};
constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};
constexpr double halfPi = std::numbers::pi / 2.0;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void checkJacobian() {
    const auto quarterTurn = Transform3D::fromAxisAngle(zAxis, halfPi);
    const auto base = Transform3D::fromTranslation({1.0, 2.0, 3.0}) * quarterTurn;
    std::array arm{
        Joint3D{xAxis * 2.0, halfPi, Transform3D::fromTranslation({0.0, 2.0, 0.0})},
        Joint3D{yAxis * 3.0, halfPi, Transform3D::fromTranslation({0.0, 0.0, 1.0}) * quarterTurn},
        Joint3D{zAxis * 0.5, -halfPi, Transform3D::fromTranslation({1.0, 0.0, 0.0})}
    };

    const auto knownColumns = endEffectorJacobian3D(arm, forwardKinematics3D(arm, base));
    const std::array expectedLinear{Vec3{2.0, 0.0, 1.0}, Vec3{-1.0, -1.0, 0.0}, Vec3{0.0, 0.0, 1.0}};
    const std::array expectedAngular{yAxis, zAxis, yAxis};
    require(knownColumns.size() == arm.size(), "Expected one column per joint");
    for (std::size_t i = 0; i < arm.size(); ++i) {
        require((knownColumns[i].linear - expectedLinear[i]).length() < 1e-12 &&
                (knownColumns[i].angular - expectedAngular[i]).length() < 1e-12,
                "The known chain must produce the expected world-frame Jacobian");
    }

    arm[0].angle = 0.61;
    arm[1].angle = -0.43;
    arm[2].angle = 0.37;
    const auto frames = forwardKinematics3D(arm, base);
    const auto columns = endEffectorJacobian3D(arm, frames);
    constexpr double step = 1e-6;
    for (std::size_t i = 0; i < arm.size(); ++i) {
        auto perturbed = arm;
        perturbed[i].angle += step;
        const auto plus = forwardKinematics3D(perturbed, base).back();
        perturbed[i].angle = arm[i].angle - step;
        const auto minus = forwardKinematics3D(perturbed, base).back();
        const auto linear = (plus.translation() - minus.translation()) * (0.5 / step);

        // For each tool basis vector b, db/dq = omega x b. Summing
        // b x db/dq over the three directions gives twice omega.
        Vec3 angular{};
        for (const Vec3 basis : {xAxis, yAxis, zAxis}) {
            const Vec3 derivative = (plus.applyDirection(basis) - minus.applyDirection(basis)) *
                                    (0.5 / step);
            angular = angular + frames.back().applyDirection(basis).cross(derivative) * 0.5;
        }
        require((columns[i].linear - linear).length() < 1e-8 &&
                (columns[i].angular - angular).length() < 1e-8,
                "Each column must match finite differences of tool position and orientation");
    }
}

void checkFrameCount() {
    const auto baseOnly = forwardKinematics3D({});
    require(endEffectorJacobian3D({}, baseOnly).empty(), "An empty chain has no Jacobian columns");
    const std::array joint{Joint3D{}};
    try {
        (void)endEffectorJacobian3D(joint, baseOnly);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Mismatched frames must be rejected");
}

} // namespace

int main() {
    try {
        checkJacobian();
        checkFrameCount();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
