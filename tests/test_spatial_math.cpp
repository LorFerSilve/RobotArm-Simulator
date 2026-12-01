#include "robotics/math/Transform3D.hpp"
#include "robotics/math/Vec3.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {

using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Vec3 xAxis{1.0, 0.0, 0.0};
constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};
constexpr double pi = std::numbers::pi;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

bool near(Vec3 a, Vec3 b) {
    return (a - b).length() < 1e-12;
}

void requireInvalid(const auto& operation, const char* message) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(message);
}

void checkVectors() {
    constexpr Vec3 a{1.0, -2.0, 3.0};
    constexpr Vec3 b{4.0, 5.0, -6.0};
    static_assert(a.dot(b) == -24.0);
    static_assert(xAxis.cross(yAxis).z == 1.0);

    require(near(a + b, {5.0, 3.0, -3.0}), "Vector sum");
    require(near(a - b, {-3.0, -7.0, 9.0}), "Vector difference");
    require(near(a * 2.0, {2.0, -4.0, 6.0}), "Scalar multiplication");
    require(near(a.cross(b), {-3.0, 18.0, 13.0}), "Cross product");
    require(std::abs(Vec3{3.0, 4.0, 12.0}.length() - 13.0) < 1e-12, "Vector length");
}

void checkTransforms() {
    constexpr Transform3D identity;
    const Vec3 point{2.0, 0.0, 1.0};
    require(near(identity.applyPoint(point), point), "Default transform must be identity");
    const auto translation = Transform3D::fromTranslation({3.0, -2.0, 5.0});
    const auto rotation = Transform3D::fromAxisAngle(zAxis, pi / 2.0);

    require(near(translation.applyPoint(point), {5.0, -2.0, 6.0}) &&
            near(translation.applyDirection(point), point), "Translation must affect points");
    require(near(rotation.applyDirection(xAxis), yAxis), "Positive rotation must be right-handed");
    require(near((translation * rotation).applyPoint(point), {3.0, 0.0, 6.0}) &&
            near((rotation * translation).applyPoint(point), {2.0, 5.0, 6.0}),
            "Composition must apply the right operand first");

    // A positive 120-degree turn about (1,1,1) cycles the axes x -> y -> z -> x.
    // Its result must be independent of the scale used to represent the axis.
    for (const double scale : std::array{1.0, std::numeric_limits<double>::denorm_min(),
                                         std::numeric_limits<double>::max()}) {
        const auto cycle = Transform3D::fromAxisAngle({scale, scale, scale}, 2.0 * pi / 3.0);
        require(near(cycle.applyDirection(xAxis), yAxis) &&
                near(cycle.applyDirection(yAxis), zAxis) &&
                near(cycle.applyDirection(zAxis), xAxis),
                "Rotation about a diagonal axis must preserve the basis cycle at any scale");
    }
}

void checkRotationVectors() {
    const auto current = Transform3D::fromTranslation({1.0, -2.0, 3.0}) *
                         Transform3D::fromAxisAngle(xAxis, 0.7);
    for (const Vec3 axis : std::array{Vec3{-4.0, 2.0, 3.0}, Vec3{2.0, -4.0, 3.0},
                                      Vec3{2.0, 3.0, -4.0}}) {
        const Vec3 unit = axis * (1.0 / std::sqrt(29.0));
        for (const double angle : {1e-8, -0.75, pi - 1e-8, -pi + 1e-8, pi + 1e-5, pi}) {
            const auto target = Transform3D::fromTranslation({5.0, 2.0, -1.0}) *
                                Transform3D::fromAxisAngle(axis, angle) * current;
            const auto rotation = current.rotationVectorTo(target);
            require(rotation.length() > 0.0 && rotation.length() <= pi + 1e-12,
                    "The orientation error must use a shortest nonzero rotation");
            if (angle != pi)
                require(near(rotation, unit * std::remainder(angle, 2.0 * pi)),
                        "Orientation error must use the signed rotation in world axes");
            const auto recovered = Transform3D::fromAxisAngle(rotation, rotation.length());
            for (const Vec3 direction : {xAxis, yAxis, zAxis}) {
                require(near(recovered.applyDirection(current.applyDirection(direction)),
                             target.applyDirection(direction)),
                        "The rotation vector must reconstruct the target orientation");
            }
        }
    }
    require(near(current.rotationVectorTo(Transform3D::fromTranslation({2.0, 0.0, 0.0}) * current), {}),
            "A translated pose with the same orientation must have zero rotation error");
}

void checkInvalidTransforms() {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    requireInvalid([] { (void)Transform3D::fromAxisAngle({}, 0.0); },
                   "A zero rotation axis must be rejected");
    requireInvalid([&] { (void)Transform3D::fromAxisAngle({0.0, inf, 1.0}, 0.0); },
                   "A non-finite rotation axis must be rejected");
    requireInvalid([&] { (void)Transform3D::fromAxisAngle(zAxis, nan); },
                   "A non-finite angle must be rejected");
    requireInvalid([&] { (void)Transform3D::fromTranslation({nan, 0.0, 0.0}); },
                   "A non-finite translation must be rejected");
}

} // namespace

int main() {
    try {
        checkVectors();
        checkTransforms();
        checkRotationVectors();
        checkInvalidTransforms();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
