#include "CollisionContext3D.hpp"
#include "CollisionGeometry3D.hpp"

#include "robotics/geometry/LinkRadii.hpp"
#include "robotics/kinematics/ForwardKinematics3D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace robotics::kinematics {
namespace detail {
namespace {

constexpr double roundoff = 64.0 * std::numeric_limits<double>::epsilon();

} // namespace

CollisionContext3D::CollisionContext3D(std::span<const Joint3D> joints, const CollisionScene3D& scene,
                                       const math::Transform3D& base, std::stop_token cancellation)
    : joints_(joints.begin(), joints.end()), scene_(scene), base_(base), cancellation_(cancellation) {
    geometry::validateLinkRadii(scene.linkRadii, joints.size());
    if (!geometry::validLinkRadius(scene.selfClearance) ||
        !geometry::validLinkRadius(scene.obstacleClearance) ||
        (scene.floorHeight && !std::isfinite(*scene.floorHeight)) ||
        !std::all_of(scene.obstacles.begin(), scene.obstacles.end(), geometry::validObstacle3D))
        throw std::invalid_argument("Invalid spatial collision scene");

    double reach = 0.0;
    lengths_.reserve(joints.size());
    for (const auto& joint : joints) {
        (void)joint.axis.normalized();
        if (!std::isfinite(joint.angle))
            throw std::invalid_argument("Joint angle must be finite");
        const double length = joint.linkAtZero.translation().length();
        lengths_.push_back(length);
        reach += length;
    }
    if (!std::isfinite(reach)) throw std::overflow_error("Spatial arm reach is not finite");

    for (std::size_t i = 0; i + 2 < joints.size(); ++i) {
        // A run of coincident wrist axes does not separate physical neighbours.
        bool separated = false;
        for (std::size_t j = i + 2; j < joints.size(); ++j) {
            separated = separated || lengths_[j - 1] > 0.0;
            if (separated) selfPairs_.emplace_back(i, j);
        }
    }
    const auto origin = base.translation();
    const double scale = std::max({reach, std::abs(origin.x), std::abs(origin.y), std::abs(origin.z)});
    coordinateGuard_ = (roundoff * scale) * (1.0 + static_cast<double>(joints.size()));
}

void CollisionContext3D::validateAngles(std::span<const double> angles) const {
    if (angles.size() != joints_.size() ||
        !std::all_of(angles.begin(), angles.end(), [](double angle) { return std::isfinite(angle); }))
        throw std::invalid_argument("Spatial collision angles must be finite and match the joint count");
}

std::vector<math::Transform3D> CollisionContext3D::framesAt(std::span<const double> angles) {
    for (std::size_t i = 0; i < angles.size(); ++i) joints_[i].angle = angles[i];
    return forwardKinematics3D(joints_, base_);
}

bool CollisionContext3D::poseClear(std::span<const math::Transform3D> frames, double displacement) const {
    if (cancellation_.stop_requested() || !std::isfinite(displacement)) return false;
    const double coordinateLimit = std::numeric_limits<double>::max() - displacement;
    for (const auto& frame : frames) {
        const auto point = frame.translation();
        if (std::max({std::abs(point.x), std::abs(point.y), std::abs(point.z)}) > coordinateLimit)
            return false;
    }
    if (!scene_.obstacles.empty() || scene_.floorHeight) {
        for (std::size_t i = 0; i < joints_.size(); ++i) {
            const double margin = scene_.obstacleClearance +
                                  geometry::linkRadiusAt(scene_.linkRadii, i) + displacement;
            const auto from = frames[i].translation();
            const auto to = frames[i + 1].translation();
            // A capsule's lowest centreline point is one of its endpoints.
            if (i > 0 && scene_.floorHeight &&
                !(std::min(from.z, to.z) - *scene_.floorHeight > margin))
                return false;
            for (const auto& obstacle : scene_.obstacles) {
                if (!geometry::detail::segmentClearOfObstacle3D(from, to, obstacle, margin))
                    return false;
            }
        }
    }
    for (const auto& [i, j] : selfPairs_) {
        const double margin = scene_.selfClearance + geometry::linkRadiusAt(scene_.linkRadii, i) +
                              geometry::linkRadiusAt(scene_.linkRadii, j) + 2.0 * displacement;
        if (!geometry::detail::segmentsClear3D(frames[i].translation(), frames[i + 1].translation(),
                                                frames[j].translation(), frames[j + 1].translation(),
                                                margin))
            return false;
    }
    return !cancellation_.stop_requested();
}

bool CollisionContext3D::clear(std::span<const double> angles) {
    validateAngles(angles);
    return !cancellation_.stop_requested() && poseClear(framesAt(angles), coordinateGuard_);
}

bool CollisionContext3D::sweep(std::span<const double> from, std::span<const double> to) {
    validateAngles(from);
    validateAngles(to);
    if (cancellation_.stop_requested()) return false;
    if (std::equal(from.begin(), from.end(), to.begin())) return clear(from);

    double angularRate = 0.0;
    double maxPointSpeed = 0.0;
    double angularRoundoff = 0.0;
    double guard = coordinateGuard_;
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        angularRate += std::abs(to[i] - from[i]);
        maxPointSpeed += lengths_[i] * angularRate;
        if (from[i] != to[i])
            angularRoundoff += roundoff * std::max(std::abs(from[i]), std::abs(to[i]));
        guard += lengths_[i] * angularRoundoff;
    }
    if (!std::isfinite(maxPointSpeed) || !std::isfinite(guard))
        throw std::overflow_error("Spatial swept movement bound is not finite");

    // A rotating joint can move a downstream point by at most its angular
    // travel times the total intervening link length. The resulting bound
    // also covers each capsule centreline by interpolation of its endpoints.
    constexpr int maxDepth = 24;
    int intervalsLeft = 4096;
    std::vector<double> angles(from.size());
    const auto certify = [&](auto&& recurse, double first, double last, int depth) -> bool {
        if (cancellation_.stop_requested() || intervalsLeft == 0) return false;
        --intervalsLeft;
        const double middle = std::midpoint(first, last);
        for (std::size_t i = 0; i < angles.size(); ++i)
            angles[i] = std::lerp(from[i], to[i], middle);
        const auto frames = framesAt(angles);
        const double displacement = ((last - first) * 0.5) * maxPointSpeed + guard;
        if (poseClear(frames, displacement)) return true;
        return depth < maxDepth && poseClear(frames, coordinateGuard_) &&
               recurse(recurse, first, middle, depth + 1) &&
               recurse(recurse, middle, last, depth + 1);
    };
    return certify(certify, 0.0, 1.0, 0) && !cancellation_.stop_requested();
}

} // namespace detail

bool armClear3D(std::span<const Joint3D> joints, const CollisionScene3D& scene,
                const math::Transform3D& base) {
    detail::CollisionContext3D collision(joints, scene, base);
    std::vector<double> angles;
    angles.reserve(joints.size());
    for (const auto& joint : joints) angles.push_back(joint.angle);
    return collision.clear(angles);
}

bool sweptArmClear3D(std::span<const Joint3D> joints, std::span<const double> from,
                     std::span<const double> to, const CollisionScene3D& scene,
                     const math::Transform3D& base, std::stop_token cancellation) {
    detail::CollisionContext3D collision(joints, scene, base, cancellation);
    return collision.sweep(from, to);
}

} // namespace robotics::kinematics
