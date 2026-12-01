#pragma once

#include "robotics/geometry/Obstacles3D.hpp"

namespace robotics::geometry::detail {

// Prevalidated queries used by the static and swept arm checks.
bool segmentClearOfObstacle3D(math::Vec3 from, math::Vec3 to,
                             const Obstacle3D& obstacle, double clearance);
bool segmentsClear3D(math::Vec3 a, math::Vec3 b, math::Vec3 c, math::Vec3 d,
                     double clearance);

} // namespace robotics::geometry::detail
