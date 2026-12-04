#pragma once

#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/PathPlanning3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <stop_token>
#include <vector>

namespace robotarm::demo {

struct DemoScene3D {
    static constexpr double floorHalfSize = 6.0;
    static constexpr double maxGoalHeight = 3.0;

    // The base yaws about world Z. Both pitch axes follow that yaw and stay parallel.
    std::array<robotics::kinematics::Joint3D, 3> start{{
        {{0.0, 0.0, 1.0}, -0.82, robotics::math::Transform3D::fromTranslation({0.0, 0.0, 0.52})},
        {{0.0, 1.0, 0.0}, -0.43, robotics::math::Transform3D::fromTranslation({1.15, 0.0, 0.0})},
        {{0.0, 1.0, 0.0}, 0.82, robotics::math::Transform3D::fromTranslation({0.86, 0.0, 0.0})}
    }};
    std::array<robotics::kinematics::JointLimits3D, 3> limits{{
        {-2.6, 2.6}, {-1.35, -0.25}, {-0.20, 1.10}
    }};
    std::array<double, 3> goal{0.85, -0.56, 0.54};
    robotics::kinematics::CollisionScene3D collision{
        .obstacles = {robotics::geometry::Sphere3D{{1.38, 0.0, 0.83}, 0.28}},
        .linkRadii = {0.235, 0.18, 0.145},
        .selfClearance = 0.03,
        .obstacleClearance = 0.02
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
        std::stop_token stop = {}) const {
        return robotics::kinematics::planPositionPath3D(poseAt(angles), limits, target, collision, {}, {}, stop);
    }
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

// Preview each certified edge using the same joint-space interpolation.
// The clock is for display, with a constant angular rate per edge.
class RoutePreview3D {
public:
    explicit RoutePreview3D(const robotics::kinematics::PlannedJointPath3D& plan) {
        if (!plan.found()) throw std::invalid_argument("Preview requires a path");
        constexpr double previewRate = 0.65;
        angles_.reserve(plan.waypoints.size());
        times_.reserve(plan.waypoints.size());
        for (const auto& waypoint : plan.waypoints) {
            std::array<double, 3> angles{};
            if (waypoint.size() != angles.size())
                throw std::invalid_argument("Preview joint count must match the demo arm");
            std::copy(waypoint.begin(), waypoint.end(), angles.begin());
            if (angles_.empty()) {
                times_.push_back(0.0);
            } else {
                double travel = 0.0;
                for (std::size_t i = 0; i < angles.size(); ++i)
                    travel = std::max(travel, std::abs(angles[i] - angles_.back()[i]));
                times_.push_back(times_.back() + travel / previewRate);
            }
            angles_.push_back(angles);
        }
    }

    [[nodiscard]] double duration() const noexcept { return times_.back(); }

    [[nodiscard]] std::array<double, 3> anglesAt(double time) const {
        if (time <= 0.0) return angles_.front();
        if (time >= duration()) return angles_.back();
        const auto next = static_cast<std::size_t>(
            std::upper_bound(times_.begin(), times_.end(), time) - times_.begin());
        const double fraction = (time - times_[next - 1]) / (times_[next] - times_[next - 1]);
        std::array<double, 3> angles{};
        for (std::size_t i = 0; i < angles.size(); ++i)
            angles[i] = std::lerp(angles_[next - 1][i], angles_[next][i], fraction);
        return angles;
    }

private:
    std::vector<std::array<double, 3>> angles_;
    std::vector<double> times_;
};

} // namespace robotarm::demo
