#include "robotics/kinematics/Jacobian3D.hpp"

#include <cstddef>
#include <stdexcept>

namespace robotics::kinematics {

std::vector<JacobianColumn3D> endEffectorJacobian3D(
    std::span<const Joint3D> joints, std::span<const math::Transform3D> frames) {
    if (frames.empty() || frames.size() - 1 != joints.size())
        throw std::invalid_argument("Spatial Jacobian requires the base and one frame per joint");

    std::vector<JacobianColumn3D> columns;
    columns.reserve(joints.size());
    const auto tip = frames.back().translation();
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const auto axis = frames[i].applyDirection(joints[i].axis.normalized());
        const auto linear = axis.cross(tip - frames[i].translation());
        if (!linear.isFinite() || !axis.isFinite())
            throw std::overflow_error("Spatial Jacobian column is not finite");
        columns.push_back({linear, axis});
    }
    return columns;
}

} // namespace robotics::kinematics
