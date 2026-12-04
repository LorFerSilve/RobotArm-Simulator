#pragma once

#include "robotics/math/Transform3D.hpp"

namespace robotics::kinematics {

struct Joint3D {
    math::Vec3 axis{0.0, 0.0, 1.0}; // Finite, nonzero axis in the incoming joint frame.
    double angle{};                 // Relative rotation in radians.
    math::Transform3D linkAtZero{}; // Child pose at zero rotation, with translation in metres.
};

struct JointLimits3D {
    double minAngle{}; // Inclusive, radians.
    double maxAngle{};
    double maxAngularSpeed{2.0};        // rad/s when timing a trajectory.
    double maxAngularAcceleration{6.0}; // rad/s^2 when timing a trajectory.
};

} // namespace robotics::kinematics
