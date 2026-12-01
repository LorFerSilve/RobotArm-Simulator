#pragma once

#include "robotics/kinematics/SweptCollision3D.hpp"

#include <cstddef>
#include <utility>

namespace robotics::kinematics::detail {

// Shared by the public collision checks and the planner so that every
// candidate uses the same scene, adjacency rules and sweep certificate.
class CollisionContext3D {
public:
    CollisionContext3D(std::span<const Joint3D> joints, const CollisionScene3D& scene,
                       const math::Transform3D& base, std::stop_token cancellation = {});

    [[nodiscard]] bool clear(std::span<const double> angles);
    [[nodiscard]] bool sweep(std::span<const double> from, std::span<const double> to);

private:
    [[nodiscard]] std::vector<math::Transform3D> framesAt(std::span<const double> angles);
    [[nodiscard]] bool poseClear(std::span<const math::Transform3D> frames,
                                  double displacement) const;
    void validateAngles(std::span<const double> angles) const;

    std::vector<Joint3D> joints_;
    const CollisionScene3D& scene_;
    const math::Transform3D& base_;
    std::stop_token cancellation_;
    std::vector<double> lengths_;
    std::vector<std::pair<std::size_t, std::size_t>> selfPairs_;
    double coordinateGuard_{};
};

} // namespace robotics::kinematics::detail
