#pragma once

#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/PathPlanning3D.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stop_token>

namespace robotarm::demo {

struct DemoScene3D {
    static constexpr double floorHalfSize = 6.0;
    static constexpr double floorHeight = -0.02;
    static constexpr double maxGoalHeight = 3.0;

    // The base yaws about world Z. Both pitch axes follow that yaw and stay parallel.
    std::array<robotics::kinematics::Joint3D, 3> start{{
        {{0.0, 0.0, 1.0}, -0.82, robotics::math::Transform3D::fromTranslation({0.0, 0.0, 0.52})},
        {{0.0, 1.0, 0.0}, -0.43, robotics::math::Transform3D::fromTranslation({1.15, 0.0, 0.0})},
        {{0.0, 1.0, 0.0}, 0.82, robotics::math::Transform3D::fromTranslation({0.86, 0.0, 0.0})}
    }};
    std::array<robotics::kinematics::JointLimits3D, 3> limits{{
        {-std::numbers::pi, std::numbers::pi, 0.95, 3.0},
        {-1.8, 0.30, 0.75, 2.2}, {-2.35, 2.35, 1.05, 3.4}
    }};
    std::array<double, 3> goal{0.85, -0.56, 0.54};
    robotics::kinematics::CollisionScene3D collision{
        .obstacles = {robotics::geometry::Sphere3D{{1.38, 0.0, 0.83}, 0.28}},
        .linkRadii = {0.235, 0.18, 0.145},
        .selfClearance = 0.03,
        .obstacleClearance = 0.02,
        .floorHeight = floorHeight
    };

    [[nodiscard]] std::array<double, 3> startAngles() const {
        return {start[0].angle, start[1].angle, start[2].angle};
    }

    [[nodiscard]] auto poseAt(const std::array<double, 3>& angles) const {
        auto pose = start;
        for (std::size_t i = 0; i < pose.size(); ++i) pose[i].angle = angles[i];
        return pose;
    }

    [[nodiscard]] robotics::math::Vec3 tipAt(const std::array<double, 3>& angles) const {
        return robotics::kinematics::forwardKinematics3D(poseAt(angles)).back().translation();
    }

    [[nodiscard]] robotics::kinematics::PlannedJointPath3D planFrom(
        const std::array<double, 3>& angles, robotics::math::Vec3 target,
        std::stop_token stop = {}) const;
};

// Pick a point in the visible scene at the chosen height above the floor.
[[nodiscard]] inline std::optional<robotics::math::Vec3> goalOnPlane(
    robotics::math::Vec3 origin, robotics::math::Vec3 direction, double height) {
    if (!origin.isFinite() || !direction.isFinite() || !std::isfinite(height) ||
        height < 0.0 || height > DemoScene3D::maxGoalHeight || std::abs(direction.z) < 1e-6)
        return std::nullopt;
    const double distance = (height - origin.z) / direction.z;
    const auto point = origin + direction * distance;
    if (distance < 0.0 || !point.isFinite() || std::abs(point.x) > DemoScene3D::floorHalfSize ||
        std::abs(point.y) > DemoScene3D::floorHalfSize)
        return std::nullopt;
    return robotics::math::Vec3{point.x, point.y, height};
}

} // namespace robotarm::demo
