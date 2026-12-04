#pragma once

#include "robotics/kinematics/PathPlanning3D.hpp"

#include <span>
#include <vector>

namespace robotics::kinematics {

// Assign times to an already collision-checked joint-space path. All joints
// follow the same progress along each edge and come to rest at the waypoints.
class JointTrajectory3D {
public:
    JointTrajectory3D(PlannedJointPath3D path, std::span<const JointLimits3D> limits);

    [[nodiscard]] double duration() const noexcept { return times_.back(); }
    // Seconds since departure, with consecutive duplicate waypoints removed.
    [[nodiscard]] std::span<const double> waypointTimes() const noexcept { return times_; }

    // Write one value per joint to each supplied, distinct output span.
    // Before departure and after arrival the endpoint is held at rest.
    void sample(double time, std::span<double> angles,
                std::span<double> angularVelocities = {},
                std::span<double> angularAccelerations = {}) const;

private:
    std::vector<std::vector<double>> waypoints_;
    std::vector<double> times_;
};

} // namespace robotics::kinematics
