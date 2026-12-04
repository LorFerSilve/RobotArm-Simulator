#include "robotics/kinematics/JointTrajectory3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace {

using robotics::kinematics::JointLimits3D;
using robotics::kinematics::JointTrajectory3D;
using robotics::kinematics::PlannedJointPath3D;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

template <typename Exception, typename Action>
void requireThrows(const Action& action, const char* message) {
    try {
        action();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error(message);
}

void checkTimedCorner() {
    constexpr std::array limits{JointLimits3D{-2.0, 2.0, 0.35, 18.0},
                                JointLimits3D{-2.0, 2.0, 4.0, 0.70},
                                JointLimits3D{0.2, 0.2, 0.5, 1.5}};
    const PlannedJointPath3D path{.waypoints = {{0.0, 0.0, 0.2}, {1.0, -0.25, 0.2}, {0.95, 0.75, 0.2}}};
    const JointTrajectory3D trajectory(path, limits);
    const auto times = trajectory.waypointTimes();
    require(times.size() == path.waypoints.size() && times[0] == 0.0 && times[1] > 0.0 &&
            times[2] > times[1] && times[2] == trajectory.duration(),
            "Moving edges must have positive durations");

    std::array<double, 3> angles{}, speeds{}, accelerations{};
    for (std::size_t i = 0; i < times.size(); ++i) {
        trajectory.sample(times[i], angles, speeds, accelerations);
        require(std::equal(angles.begin(), angles.end(), path.waypoints[i].begin()) &&
                speeds == std::array<double, 3>{} && accelerations == std::array<double, 3>{},
                "Each waypoint must be visited exactly with zero velocity and acceleration");
    }

    for (std::size_t i = 1; i < times.size(); ++i) {
        const auto& from = path.waypoints[i - 1];
        const auto& to = path.waypoints[i];
        double previousProgress = 0.0;
        for (int j = 0; j <= 64; ++j) {
            trajectory.sample(std::lerp(times[i - 1], times[i], j / 64.0), angles, speeds, accelerations);
            const double progress = (angles[0] - from[0]) / (to[0] - from[0]);
            require(progress >= previousProgress && progress <= 1.0,
                    "Trajectory progress must stay on the original edge and never reverse");
            for (std::size_t k = 0; k < angles.size(); ++k) {
                require(std::abs(angles[k] - std::lerp(from[k], to[k], progress)) < 1e-10,
                        "All joints must share one progress along the edge");
                require(std::abs(speeds[k]) <= limits[k].maxAngularSpeed &&
                        std::abs(accelerations[k]) <= limits[k].maxAngularAcceleration,
                        "Both motion limits must hold for every joint, including the locked joint");
            }
            previousProgress = progress;
        }
    }

    trajectory.sample(std::midpoint(times[0], times[1]), angles, speeds, accelerations);
    require(std::abs(speeds[0] - limits[0].maxAngularSpeed) < 1e-10 && speeds[1] < 0.0,
            "The first joint's speed limit must determine the first edge's duration");
    const double peakAccelerationTime = std::lerp(times[1], times[2], (1.0 - 1.0 / std::sqrt(3.0)) / 2.0);
    trajectory.sample(peakAccelerationTime, angles, speeds, accelerations);
    require(std::abs(accelerations[1] - limits[1].maxAngularAcceleration) < 1e-10,
            "The second joint's acceleration limit must determine the next edge's duration");

    constexpr double dt = 0.001;
    std::array<double, 3> before{}, after{};
    trajectory.sample(peakAccelerationTime - dt, before);
    trajectory.sample(peakAccelerationTime + dt, after);
    require(std::abs((after[1] - before[1]) / (2.0 * dt) - speeds[1]) < 2e-6 &&
            std::abs((after[1] - 2.0 * angles[1] + before[1]) / (dt * dt) - accelerations[1]) < 2e-6,
            "Reported velocity and acceleration must agree with the sampled motion");

    trajectory.sample(-1.0, angles, speeds, accelerations);
    require(angles == std::array{0.0, 0.0, 0.2} && speeds == std::array<double, 3>{} &&
            accelerations == std::array<double, 3>{}, "The initial pose must be held before departure");
    trajectory.sample(trajectory.duration() + 1.0, angles, speeds, accelerations);
    require(angles == std::array{0.95, 0.75, 0.2} && speeds == std::array<double, 3>{} &&
            accelerations == std::array<double, 3>{}, "The final pose must be held after arrival");
}

void checkStationaryAndInvalidTrajectories() {
    constexpr std::array limits{JointLimits3D{-1.0, 1.0}};
    const JointTrajectory3D still({.waypoints = {{0.25}, {0.25}, {0.25}}}, limits);
    require(still.duration() == 0.0 && still.waypointTimes().size() == 1,
            "Duplicate waypoints must not introduce zero-duration edges");
    std::array<double, 1> angle{}, speed{1.0}, acceleration{1.0};
    still.sample(0.5, angle, speed, acceleration);
    require(angle[0] == 0.25 && speed[0] == 0.0 && acceleration[0] == 0.0,
            "A stationary trajectory must hold its single pose at rest");

    const PlannedJointPath3D path{.waypoints = {{0.0}, {0.5}}};
    auto invalidLimits = limits;
    invalidLimits[0].maxAngularSpeed = 0.0;
    requireThrows<std::invalid_argument>([&] { const JointTrajectory3D invalid(path, invalidLimits); },
                                         "Zero speed must be rejected when assigning times");
    invalidLimits = limits;
    invalidLimits[0].maxAngularAcceleration = std::numeric_limits<double>::infinity();
    requireThrows<std::invalid_argument>([&] { const JointTrajectory3D invalid(path, invalidLimits); },
                                         "Non-finite acceleration must be rejected when assigning times");
    requireThrows<std::invalid_argument>([&] { const JointTrajectory3D invalid({.waypoints = {{0.0}, {1.1}}}, limits); },
                                         "A waypoint outside the configured angle limits must be rejected");
    invalidLimits = limits;
    invalidLimits[0].maxAngularSpeed = std::numeric_limits<double>::denorm_min();
    requireThrows<std::overflow_error>([&] { const JointTrajectory3D invalid(path, invalidLimits); },
                                       "An unrepresentable duration must be rejected");
    requireThrows<std::invalid_argument>([&] { still.sample(0.5, {}); },
                                         "A mismatched output span must be rejected");
}

} // namespace

int main() {
    try {
        checkTimedCorner();
        checkStationaryAndInvalidTrajectories();
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
