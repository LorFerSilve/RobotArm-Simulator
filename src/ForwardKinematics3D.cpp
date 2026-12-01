#include "robotics/kinematics/ForwardKinematics3D.hpp"

namespace robotics::kinematics {

std::vector<math::Transform3D> forwardKinematics3D(
    std::span<const Joint3D> joints, const math::Transform3D& base) {
    std::vector<math::Transform3D> frames;
    frames.reserve(joints.size() + 1);
    frames.push_back(base);
    for (const auto& joint : joints) {
        const auto rotation = math::Transform3D::fromAxisAngle(joint.axis, joint.angle);
        frames.push_back(frames.back() * rotation * joint.linkAtZero);
    }
    return frames;
}

} // namespace robotics::kinematics
