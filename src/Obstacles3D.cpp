#include "CollisionGeometry3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <type_traits>

namespace robotics::geometry {
namespace {

using math::Vec3;
constexpr double roundoff = 64.0 * std::numeric_limits<double>::epsilon();

double largestCoordinate(Vec3 point) {
    return std::max({std::abs(point.x), std::abs(point.y), std::abs(point.z)});
}

Vec3 dividedBy(Vec3 point, double scale) {
    return {point.x / scale, point.y / scale, point.z / scale};
}

Vec3 closestOnSegment(Vec3 point, Vec3 from, Vec3 to) {
    const auto direction = to - from;
    const double squaredLength = direction.dot(direction);
    if (squaredLength == 0.0) return from;
    const double fraction = std::clamp((point - from).dot(direction) / squaredLength, 0.0, 1.0);
    return from + direction * fraction;
}

Vec3 outsideBox(Vec3 point, Vec3 extents) {
    return {point.x - std::clamp(point.x, -extents.x, extents.x),
            point.y - std::clamp(point.y, -extents.y, extents.y),
            point.z - std::clamp(point.z, -extents.z, extents.z)};
}

Vec3 closestBoxOffset(Vec3 from, Vec3 to, Vec3 extents) {
    const Vec3 direction = to - from;
    const std::array start{from.x, from.y, from.z};
    const std::array delta{direction.x, direction.y, direction.z};
    const std::array extent{extents.x, extents.y, extents.z};
    std::array<double, 8> breaks{0.0, 1.0};
    std::size_t count = 2;
    for (std::size_t i = 0; i < start.size(); ++i) {
        if (delta[i] == 0.0) continue;
        for (const double side : {-extent[i], extent[i]}) {
            const double fraction = (side - start[i]) / delta[i];
            if (fraction > 0.0 && fraction < 1.0) breaks[count++] = fraction;
        }
    }
    std::sort(breaks.begin(), breaks.begin() + static_cast<std::ptrdiff_t>(count));

    // Between slab crossings the squared distance to the box is quadratic.
    Vec3 closest = outsideBox(from, extents);
    for (std::size_t i = 1; i < count; ++i) {
        const double middle = std::midpoint(breaks[i - 1], breaks[i]);
        const Vec3 offset = outsideBox(from + direction * middle, extents);
        const Vec3 active{offset.x == 0.0 ? 0.0 : direction.x,
                          offset.y == 0.0 ? 0.0 : direction.y,
                          offset.z == 0.0 ? 0.0 : direction.z};
        const double curvature = active.dot(active);
        const double fraction = curvature == 0.0 ? middle :
            std::clamp(middle - offset.dot(active) / curvature, breaks[i - 1], breaks[i]);
        const auto candidate = outsideBox(from + direction * fraction, extents);
        if (candidate.dot(candidate) < closest.dot(closest)) closest = candidate;
    }
    return closest;
}

// A closest-point candidate supplies a direction. The projected separation
// of the full shapes certifies the result even when the candidate is inexact.
bool separatesObstacle(Vec3 from, Vec3 to, Vec3 direction, Vec3 extents, double margin) {
    const double distance = direction.length();
    if (!(distance > roundoff)) return false;
    const auto axis = dividedBy(direction, distance);
    const double support = std::abs(axis.x) * extents.x + std::abs(axis.y) * extents.y +
                           std::abs(axis.z) * extents.z;
    return std::min(from.dot(axis), to.dot(axis)) > support + margin + roundoff;
}

} // namespace

bool validObstacle3D(const Obstacle3D& obstacle) noexcept {
    if (obstacle.valueless_by_exception()) return false;
    return std::visit([](const auto& shape) {
        if (!shape.center.isFinite()) return false;
        if constexpr (std::is_same_v<std::decay_t<decltype(shape)>, Sphere3D>)
            return std::isfinite(shape.radius) && shape.radius > 0.0;
        else
            return shape.halfExtents.isFinite() && shape.halfExtents.x > 0.0 &&
                   shape.halfExtents.y > 0.0 && shape.halfExtents.z > 0.0;
    }, obstacle);
}

bool segmentHitsObstacle3D(Vec3 from, Vec3 to, const Obstacle3D& obstacle, double clearance) {
    if (!from.isFinite() || !to.isFinite() || !validObstacle3D(obstacle) ||
        !std::isfinite(clearance) || clearance < 0.0)
        throw std::invalid_argument("Invalid spatial obstacle or segment clearance query");
    return !detail::segmentClearOfObstacle3D(from, to, obstacle, clearance);
}

namespace detail {

bool segmentClearOfObstacle3D(Vec3 from, Vec3 to, const Obstacle3D& obstacle, double clearance) {
    if (!std::isfinite(clearance)) return false;
    return std::visit([&](const auto& shape) {
        constexpr bool sphere = std::is_same_v<std::decay_t<decltype(shape)>, Sphere3D>;
        const double extent = [&] {
            if constexpr (sphere) return shape.radius;
            else return largestCoordinate(shape.halfExtents);
        }();
        const double scale = std::max({largestCoordinate(from), largestCoordinate(to),
                                       largestCoordinate(shape.center), extent, clearance});
        const Vec3 center = dividedBy(shape.center, scale);
        const Vec3 a = dividedBy(from, scale) - center;
        const Vec3 b = dividedBy(to, scale) - center;
        if constexpr (sphere) {
            return separatesObstacle(a, b, closestOnSegment({}, a, b), {},
                                     clearance / scale + shape.radius / scale);
        } else {
            const Vec3 extents = dividedBy(shape.halfExtents, scale);
            return separatesObstacle(a, b, closestBoxOffset(a, b, extents), extents, clearance / scale);
        }
    }, obstacle);
}

bool segmentsClear3D(Vec3 a, Vec3 b, Vec3 c, Vec3 d, double clearance) {
    const double scale = std::max({largestCoordinate(a), largestCoordinate(b),
                                   largestCoordinate(c), largestCoordinate(d), clearance});
    if (!(scale > 0.0) || !std::isfinite(scale)) return false;
    a = dividedBy(a, scale);
    b = dividedBy(b, scale);
    c = dividedBy(c, scale);
    d = dividedBy(d, scale);

    Vec3 closest = a - closestOnSegment(a, c, d);
    const auto consider = [&](Vec3 offset) {
        if (offset.dot(offset) < closest.dot(closest)) closest = offset;
    };
    consider(b - closestOnSegment(b, c, d));
    consider(closestOnSegment(c, a, b) - c);
    consider(closestOnSegment(d, a, b) - d);

    // The remaining candidate is interior to both segments. The squared
    // cross product avoids subtracting two nearly equal dot products.
    const auto u = b - a;
    const auto v = d - c;
    const auto normal = u.cross(v);
    const double denominator = normal.dot(normal);
    if (denominator > 0.0) {
        const auto offset = c - a;
        const double s = offset.cross(v).dot(normal) / denominator;
        const double t = offset.cross(u).dot(normal) / denominator;
        if (s >= 0.0 && s <= 1.0 && t >= 0.0 && t <= 1.0)
            consider((a + u * s) - (c + v * t));
    }

    const double distance = closest.length();
    if (!(distance > roundoff)) return false;
    const auto axis = dividedBy(closest, distance);
    const double separation = std::min(a.dot(axis), b.dot(axis)) -
                              std::max(c.dot(axis), d.dot(axis));
    return separation > clearance / scale + roundoff;
}

} // namespace detail
} // namespace robotics::geometry
