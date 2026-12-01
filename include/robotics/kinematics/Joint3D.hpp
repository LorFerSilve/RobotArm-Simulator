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
};

} // namespace robotics::kinematics
