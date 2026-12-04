#include "robotics/geometry/Obstacles3D.hpp"
#include "robotics/kinematics/SweptCollision3D.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <stop_token>

namespace {

using robotics::geometry::Box3D;
using robotics::geometry::Sphere3D;
using robotics::geometry::segmentHitsObstacle3D;
using robotics::kinematics::CollisionScene3D;
using robotics::kinematics::Joint3D;
using robotics::kinematics::armClear3D;
using robotics::kinematics::sweptArmClear3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Vec3 yAxis{0.0, 1.0, 0.0};
constexpr Vec3 zAxis{0.0, 0.0, 1.0};
constexpr double pi = std::numbers::pi;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Joint3D link(Vec3 offset, double angle = 0.0, Vec3 axis = zAxis) {
    return {axis, angle, Transform3D::fromTranslation(offset)};
}

void checkObstacles() {
    const Vec3 from{};
    const Vec3 to{2.0, 0.0, 0.0};
    const Sphere3D sphere{{1.0, 0.3, 0.0}, 0.2};
    require(segmentHitsObstacle3D(from, to, sphere, 0.1) &&
            !segmentHitsObstacle3D(from, to, sphere, 0.09),
            "Capsule tangency to a sphere must count as contact");
    const Box3D corner{{1.0, 1.0, 1.0}, {0.5, 0.5, 0.5}};
    require(!segmentHitsObstacle3D(from, to, corner, 0.70) &&
            segmentHitsObstacle3D(from, to, corner, 0.71),
            "The box corner must use Euclidean clearance");
    require(segmentHitsObstacle3D({0.0, 0.0, -2.0}, {0.0, 0.0, 2.0},
                                 Box3D{{}, {0.5, 0.5, 0.5}}),
            "A segment can pierce a box between its endpoints");
    const std::array longArm{link({1e155, 0.0, 0.0})};
    CollisionScene3D scene;
    scene.obstacles.push_back(Sphere3D{{5e154, 0.0, 0.0}, 1e145});
    require(!armClear3D(longArm, scene), "Squared-distance overflow must never hide an obstacle");
}

void checkSelfCollision() {
    CollisionScene3D scene;
    scene.linkRadii = {0.05, 0.0, 0.03};
    scene.selfClearance = 0.02;
    const std::array tangent{link({2.0, 0.0, 0.0}), link({-1.0, -1.0, 0.1}), link({0.0, 2.0, 0.0})};
    const std::array separated{link({2.0, 0.0, 0.0}), link({-1.0, -1.0, 0.11}), link({0.0, 2.0, 0.0})};
    require(!armClear3D(tangent, scene) && armClear3D(separated, scene),
            "Skew nonadjacent capsules must respect both radii and the configured gap");

    for (const double scale : {1e-80, 1.0, 1e70}) {
        const std::array crossed{link({2.0 * scale, 0.0, 0.0}),
                                 link({-2.0 * scale, -1e-7 * scale, 0.0}),
                                 link({2.0 * scale, 2e-7 * scale, 0.0})};
        require(!armClear3D(crossed), "Nearly parallel centrelines can cross at any scale");
    }

    const std::array wrist{link({1.0, 0.0, 0.0}), link({}), link({1.0, 0.0, 0.0})};
    scene.linkRadii = {0.05, 0.05, 0.05};
    require(armClear3D(wrist, scene), "A coincident wrist axis must preserve physical adjacency");
    scene.obstacles.push_back(Sphere3D{{1.0, 0.0, 0.0}, 0.02});
    require(!armClear3D(wrist, scene), "A wrist at an obstacle must report contact");
}

void checkSweptObstacles() {
    const std::array arm{link({2.0, 0.0, 0.0}, 0.0, yAxis)};
    const std::array start{0.0};
    const std::array end{2.0 * pi};
    const auto base = Transform3D::fromTranslation({1.0, 2.0, -1.0}) *
                      Transform3D::fromAxisAngle(zAxis, 0.3);
    constexpr double angle = 0.017;
    const auto center = base.applyPoint({1.3 * std::cos(angle), 0.0, -1.3 * std::sin(angle)});
    CollisionScene3D scene;
    scene.linkRadii = {0.00005};
    scene.obstacleClearance = 0.0001;
    scene.obstacles.push_back(Sphere3D{center, 0.0008});

    // Both endpoints and the old fixed angular samples miss the obstacle.
    const auto intervals = static_cast<int>(std::ceil(2.0 * pi / 0.04));
    auto sample = arm;
    for (int i = 0; i <= intervals; ++i) {
        sample[0].angle = 2.0 * pi * i / intervals;
        require(armClear3D(sample, scene, base), "The narrow fixture must evade fixed samples");
    }
    require(!sweptArmClear3D(arm, start, end, scene, base),
            "Continuous checking must reject the intermediate collision");
    scene.obstacles.front() = Sphere3D{center + base.applyDirection({0.0, 0.02, 0.0}), 0.0008};
    require(sweptArmClear3D(arm, start, end, scene, base),
            "A nearby obstacle separated from the swept plane must certify");

    std::stop_source stop;
    stop.request_stop();
    require(!sweptArmClear3D(arm, start, end, scene, base, stop.get_token()),
            "A cancelled sweep must fail closed");
}

void checkSweptSelfCollision() {
    const std::array from{-0.2801284757719924, 2.421035427174905, 1.6603937035528296, 2.0099474929725223};
    const std::array to{-0.728984788994322, 1.2291495140475175, 0.6115497954736806, 1.934674912047273};
    const auto unit = link({1.0, 0.0, 0.0});
    const std::array arm{unit, unit, unit, unit};
    CollisionScene3D scene;
    scene.selfClearance = 0.1;
    require(sweptArmClear3D(arm, from, from, scene) && sweptArmClear3D(arm, to, to, scene),
            "The two endpoint configurations must be self-safe");
    require(!sweptArmClear3D(arm, from, to, scene),
            "An intermediate self-collision must invalidate the edge");
}

void checkFloor() {
    auto arm = std::array{link({0.0, 0.0, 0.5}), link({1.0, 0.0, 0.0}, 0.0, yAxis)};
    CollisionScene3D scene{.linkRadii = {0.25, 0.125}, .obstacleClearance = 0.125, .floorHeight = 0.0};
    const std::array start{0.0, 0.0}, below{0.0, pi}, above{0.0, -pi};
    require(armClear3D(arm, scene), "The mount may touch the floor while the moving link remains clear");
    arm[1].angle = pi;
    require(armClear3D(arm, scene), "Both ends of the downward sweep must be clear");
    require(!sweptArmClear3D(arm, start, below, scene) && sweptArmClear3D(arm, start, above, scene),
            "The floor must reject a crossing between clear endpoints and allow the upward sweep");

    arm[1].angle = 0.0;
    scene.floorHeight = 0.25;
    require(!armClear3D(arm, scene), "Tangency at the configured floor clearance counts as contact");
}

void checkSweepOverflow() {
    const std::array arm{link({3.3e307, 0.0, 0.0})};
    const auto base = Transform3D::fromTranslation({1.5e308, 0.0, 0.0});
    const std::array from{-1.6};
    const std::array to{0.6};
    require(sweptArmClear3D(arm, from, from, {}, base) &&
            sweptArmClear3D(arm, to, to, {}, base),
            "The overflow fixture must have representable endpoints");
    bool certified = false;
    try {
        certified = sweptArmClear3D(arm, from, to, {}, base);
    } catch (const std::overflow_error&) {
        return;
    }
    require(!certified, "A swept pose that exceeds the coordinate range must fail closed");
}

void checkInvalidScene() {
    const std::array arm{link({1.0, 0.0, 0.0})};
    CollisionScene3D scene;
    scene.linkRadii = {0.1, 0.1};
    try {
        (void)armClear3D(arm, scene);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Mismatched link radii must be rejected");
}

} // namespace

int main() {
    try {
        checkObstacles();
        checkSelfCollision();
        checkSweptObstacles();
        checkSweptSelfCollision();
        checkFloor();
        checkSweepOverflow();
        checkInvalidScene();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
