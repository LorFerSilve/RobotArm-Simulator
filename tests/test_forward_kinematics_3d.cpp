#include "robotics/kinematics/ForwardKinematics.hpp"
#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/math/Transform3D.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {

using robotics::kinematics::Joint2D;
using robotics::kinematics::Joint3D;
using robotics::kinematics::forwardKinematics;
using robotics::kinematics::forwardKinematics3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr double halfPi = std::numbers::pi / 2.0;
constexpr Vec3 xAxis{1.0, 0.0, 0.0};
constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool near(Vec3 a, Vec3 b) {
    return (a - b).length() < 1e-12;
}

template <typename Exception>
void requireThrows(const auto& operation, const char* message) {
    try {
        operation();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error(message);
}

void checkSpatialChain() {
    const auto quarterTurn = Transform3D::fromAxisAngle(zAxis, halfPi);
    const auto base = Transform3D::fromTranslation({1.0, 2.0, 3.0}) * quarterTurn;
    const std::array arm{
        Joint3D{xAxis, halfPi, Transform3D::fromTranslation({0.0, 2.0, 0.0})},
        Joint3D{yAxis, halfPi, Transform3D::fromTranslation({0.0, 0.0, 1.0}) * quarterTurn},
        Joint3D{zAxis, -halfPi, Transform3D::fromTranslation({1.0, 0.0, 0.0})}
    };

    const auto frames = forwardKinematics3D(arm, base);
    require(frames.size() == arm.size() + 1, "The result must include the base and each child");
    require(near(frames[0].translation(), {1.0, 2.0, 3.0}) &&
            near(frames[1].translation(), {1.0, 2.0, 5.0}) &&
            near(frames[2].translation(), {1.0, 3.0, 5.0}) &&
            near(frames[3].translation(), {0.0, 3.0, 5.0}),
            "The known chain must move along world +z, +y, then -x");
    require(near(frames.back().applyDirection(xAxis), {-1.0, 0.0, 0.0}) &&
            near(frames.back().applyDirection(yAxis), zAxis) &&
            near(frames.back().applyDirection(zAxis), yAxis),
            "The tool orientation must include the base, joint and fixed link rotations");
}

void checkPlanarAgreement() {
    constexpr std::array<Joint2D, 4> planar{{
        {1.2, 0.7}, {0.5, -1.3}, {1.7, 0.2}, {0.4, 5.9}
    }};
    std::array<Joint3D, planar.size()> spatial{};
    for (std::size_t i = 0; i < planar.size(); ++i) {
        spatial[i].angle = planar[i].angle;
        spatial[i].linkAtZero = Transform3D::fromTranslation({planar[i].length, 0.0, 0.0});
    }

    const auto points2D = forwardKinematics(planar);
    const auto frames3D = forwardKinematics3D(spatial);
    require(frames3D.size() == points2D.size(), "Both models must return the same number of frames");
    double heading = 0.0;
    for (std::size_t i = 0; i < points2D.size(); ++i) {
        if (i > 0) heading += planar[i - 1].angle;
        require(near(frames3D[i].translation(), {points2D[i].x, points2D[i].y, 0.0}),
                "Spatial +z joints with local +x links must match planar positions");
        require(near(frames3D[i].applyDirection(xAxis), {std::cos(heading), std::sin(heading), 0.0}),
                "Spatial +z joints must preserve the accumulated planar heading");
    }
}

void checkCoincidentFrames() {
    const auto base = Transform3D::fromTranslation({4.0, -1.0, 2.0}) *
                      Transform3D::fromAxisAngle(zAxis, halfPi);
    const auto empty = forwardKinematics3D({}, base);
    require(empty.size() == 1 && near(empty[0].translation(), {4.0, -1.0, 2.0}) &&
            near(empty[0].applyDirection(xAxis), yAxis),
            "An empty chain must return the supplied base pose");

    const std::array arm{Joint3D{xAxis, halfPi}};
    const auto frames = forwardKinematics3D(arm, base);
    require(frames.size() == 2 && near(frames.back().translation(), empty[0].translation()) &&
            near(frames.back().applyDirection(yAxis), zAxis),
            "Coincident joint frames must support rotation at a shared origin");
}

void checkInvalidChain() {
    const std::array invalidAxis{Joint3D{}, Joint3D{{}, 0.1}};
    const std::array invalidAngle{Joint3D{zAxis, std::numeric_limits<double>::infinity()}};
    requireThrows<std::invalid_argument>([&] { (void)forwardKinematics3D(invalidAxis); },
                                         "A later joint with a zero axis must be rejected");
    requireThrows<std::invalid_argument>([&] { (void)forwardKinematics3D(invalidAngle); },
                                         "A joint with an infinite angle must be rejected");

    const auto hugeLink = Transform3D::fromTranslation({std::numeric_limits<double>::max(), 0.0, 0.0});
    const std::array overflowing{Joint3D{zAxis, 0.0, hugeLink}, Joint3D{zAxis, 0.0, hugeLink}};
    requireThrows<std::overflow_error>([&] { (void)forwardKinematics3D(overflowing); },
                                      "An overflowing world position must be rejected");
}

} // namespace

int main() {
    try {
        checkSpatialChain();
        checkPlanarAgreement();
        checkCoincidentFrames();
        checkInvalidChain();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
