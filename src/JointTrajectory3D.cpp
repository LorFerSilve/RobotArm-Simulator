#include "robotics/kinematics/JointTrajectory3D.hpp"

#include "QuinticTimeProfile.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robotics::kinematics {

JointTrajectory3D::JointTrajectory3D(PlannedJointPath3D path, std::span<const JointLimits3D> limits)
    : waypoints_(std::move(path.waypoints)) {
    if (path.failure != PlanningFailure3D::None || waypoints_.empty() || limits.empty())
        throw std::invalid_argument("3D trajectory requires a successful path and joint limits");
    for (const auto& limit : limits) {
        if (!std::isfinite(limit.minAngle) || !std::isfinite(limit.maxAngle) || limit.minAngle > limit.maxAngle ||
            !std::isfinite(limit.maxAngularSpeed) || limit.maxAngularSpeed <= 0.0 ||
            !std::isfinite(limit.maxAngularAcceleration) || limit.maxAngularAcceleration <= 0.0)
            throw std::invalid_argument("3D trajectory requires finite joint limits and positive motion limits");
    }
    for (const auto& pose : waypoints_) {
        if (pose.size() != limits.size())
            throw std::invalid_argument("3D trajectory waypoint joint count must match the limits");
        for (std::size_t j = 0; j < pose.size(); ++j) {
            if (!std::isfinite(pose[j]) || pose[j] < limits[j].minAngle || pose[j] > limits[j].maxAngle)
                throw std::invalid_argument("3D trajectory waypoint exceeds its joint position limits");
        }
    }

    waypoints_.erase(std::unique(waypoints_.begin(), waypoints_.end()), waypoints_.end());
    times_.reserve(waypoints_.size());
    times_.push_back(0.0);

    // The normalized quintic peaks at 15/8 in speed and 10/sqrt(3) in
    // absolute acceleration. One duration must satisfy every moving joint.
    const double accelerationScale = std::sqrt(10.0 / std::sqrt(3.0));
    constexpr double roundoffMargin = 1.0 + 8.0 * std::numeric_limits<double>::epsilon();
    for (std::size_t i = 1; i < waypoints_.size(); ++i) {
        double duration = 0.0;
        for (std::size_t j = 0; j < limits.size(); ++j) {
            const auto travel = std::abs(waypoints_[i][j] - waypoints_[i - 1][j]);
            const auto speedTime = (travel / limits[j].maxAngularSpeed) * detail::quinticMaxRate;
            const auto accelerationTime = (std::sqrt(travel) / std::sqrt(limits[j].maxAngularAcceleration)) *
                                          accelerationScale;
            duration = std::max({duration, speedTime, accelerationTime});
        }
        // Round the accumulated clock outward to keep the effective duration.
        const auto end = std::nextafter(times_.back() + duration * roundoffMargin,
                                        std::numeric_limits<double>::infinity());
        if (!std::isfinite(end)) throw std::overflow_error("3D trajectory duration overflow");
        times_.push_back(end);
    }
}

void JointTrajectory3D::sample(double time, std::span<double> angles,
                               std::span<double> angularVelocities,
                               std::span<double> angularAccelerations) const {
    const auto count = waypoints_.front().size();
    if (!std::isfinite(time) || angles.size() != count ||
        (!angularVelocities.empty() && angularVelocities.size() != count) ||
        (!angularAccelerations.empty() && angularAccelerations.size() != count))
        throw std::invalid_argument("3D trajectory sample requires finite time and matching output sizes");

    if (time <= 0.0 || time >= duration()) {
        const auto& pose = time <= 0.0 ? waypoints_.front() : waypoints_.back();
        std::copy(pose.begin(), pose.end(), angles.begin());
        std::fill(angularVelocities.begin(), angularVelocities.end(), 0.0);
        std::fill(angularAccelerations.begin(), angularAccelerations.end(), 0.0);
        return;
    }

    const auto next = static_cast<std::size_t>(std::upper_bound(times_.begin(), times_.end(), time) - times_.begin());
    const double segmentDuration = times_[next] - times_[next - 1];
    const double u = (time - times_[next - 1]) / segmentDuration;
    const double progress = std::clamp(detail::quinticProgress(u), 0.0, 1.0);
    const double rate = detail::quinticRate(u);
    const double acceleration = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u);
    for (std::size_t j = 0; j < count; ++j) {
        const double from = waypoints_[next - 1][j];
        const double to = waypoints_[next][j];
        const double averageRate = (to - from) / segmentDuration;
        angles[j] = std::lerp(from, to, progress);
        if (!angularVelocities.empty()) angularVelocities[j] = averageRate * rate;
        if (!angularAccelerations.empty())
            angularAccelerations[j] = (averageRate / segmentDuration) * acceleration;
    }
}

} // namespace robotics::kinematics
