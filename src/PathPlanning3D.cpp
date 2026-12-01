#include "robotics/kinematics/PathPlanning3D.hpp"

#include "BoundedIK3D.hpp"
#include "CollisionContext3D.hpp"
#include "JointSpaceRrt.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <utility>

namespace robotics::kinematics {
namespace {

using detail::JointAngles;
using Path = std::vector<JointAngles>;
using Failure = PlanningFailure3D;
using math::Transform3D;
using math::Vec3;

struct JointSearch {
    detail::CollisionContext3D collision;
    std::span<const JointLimits3D> limits;
    std::stop_token cancellation;
    std::mt19937 rng{0x526f626fU};

    [[nodiscard]] bool cancelled() const { return cancellation.stop_requested(); }

    [[nodiscard]] bool withinLimits(std::span<const double> angles) const {
        for (std::size_t i = 0; i < limits.size(); ++i)
            if (!(angles[i] >= limits[i].minAngle && angles[i] <= limits[i].maxAngle)) return false;
        return true;
    }

    [[nodiscard]] Failure checkStart(const JointAngles& angles) {
        if (cancelled()) return Failure::Cancelled;
        if (!withinLimits(angles)) return Failure::StartOutOfLimits;
        if (!collision.clear(angles))
            return cancelled() ? Failure::Cancelled : Failure::StartInCollision;
        return Failure::None;
    }

    [[nodiscard]] Path direct(const JointAngles& from, const JointAngles& to) {
        if (cancelled()) return {};
        if (from == to) return {from}; // Endpoints are already known to be clear.
        if (collision.sweep(from, to)) return {from, to};
        return {};
    }

    [[nodiscard]] Path detour(const JointAngles& from, const JointAngles& to, std::size_t budget) {
        if (budget == 0) return {};
        return detail::connectJointPath(from, to, rng, budget,
            [&](std::size_t i) { return std::pair{limits[i].minAngle, limits[i].maxAngle}; },
            [&](const JointAngles& a, const JointAngles& b, bool) {
                return withinLimits(a) && withinLimits(b) && collision.sweep(a, b);
            },
            [&] { return cancelled(); });
    }
};

void validateLimits(std::span<const Joint3D> joints, std::span<const JointLimits3D> limits) {
    if (joints.empty() || limits.size() != joints.size())
        throw std::invalid_argument("Spatial planning requires one set of limits per joint");
    for (const auto& limit : limits)
        if (!std::isfinite(limit.minAngle) || !std::isfinite(limit.maxAngle) ||
            limit.minAngle > limit.maxAngle)
            throw std::invalid_argument("Invalid spatial joint limits");
}

JointAngles anglesOf(std::span<const Joint3D> joints) {
    JointAngles angles;
    angles.reserve(joints.size());
    for (const auto& joint : joints) angles.push_back(joint.angle);
    return angles;
}

PlannedJointPath3D planCartesian(std::span<const Joint3D> joints,
                                 std::span<const JointLimits3D> limits, Vec3 target,
                                 const Transform3D* orientation, const CollisionScene3D& scene,
                                 const PlanningSettings3D& settings, const Transform3D& base,
                                 std::stop_token cancellation) {
    if (cancellation.stop_requested()) return {.failure = Failure::Cancelled};
    validateLimits(joints, limits);
    if (!target.isFinite() || settings.maxIkAttempts == 0)
        throw std::invalid_argument("Spatial planning requires a finite target and a positive IK budget");
    JointSearch search{detail::CollisionContext3D(joints, scene, base, cancellation), limits, cancellation};
    const auto start = anglesOf(joints);
    if (const auto failure = search.checkStart(start); failure != Failure::None)
        return {.failure = failure};

    std::vector<IKResult3D> goals;
    std::vector<Joint3D> seed(joints.begin(), joints.end());
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    bool blockedGoal = false;
    for (std::size_t attempt = 0; attempt < settings.maxIkAttempts && !search.cancelled(); ++attempt) {
        if (attempt > 0) {
            for (std::size_t i = 0; i < seed.size(); ++i)
                seed[i].angle = std::lerp(limits[i].minAngle, limits[i].maxAngle, unit(search.rng));
        }
        auto candidate = detail::solveIK3D(seed, target, orientation, settings.ik, base,
                                          limits, cancellation);
        if (!candidate.reached() || !search.withinLimits(candidate.angles)) continue;
        if (!search.collision.clear(candidate.angles)) {
            blockedGoal = true;
            continue;
        }
        if (std::any_of(goals.begin(), goals.end(), [&](const auto& other) {
                return other.angles == candidate.angles;
            })) continue;
        auto path = search.direct(start, candidate.angles);
        if (search.cancelled()) return {.failure = Failure::Cancelled};
        if (!path.empty())
            return {std::move(path), Failure::None, candidate.positionError, candidate.orientationError};
        goals.push_back(std::move(candidate));
    }
    if (search.cancelled()) return {.failure = Failure::Cancelled};
    if (goals.empty())
        return {.failure = blockedGoal ? Failure::GoalInCollision : Failure::IKSearchExhausted};

    // Share the configured RRT growth budget among the safe IK goals.
    std::size_t remaining = settings.maxRrtIterations;
    for (std::size_t i = 0; i < goals.size() && remaining > 0; ++i) {
        const auto budget = (remaining - 1) / (goals.size() - i) + 1;
        auto path = search.detour(start, goals[i].angles, budget);
        if (search.cancelled()) return {.failure = Failure::Cancelled};
        if (!path.empty())
            return {std::move(path), Failure::None, goals[i].positionError, goals[i].orientationError};
        remaining -= budget;
    }
    return {.failure = Failure::PathSearchExhausted};
}

} // namespace

PlannedJointPath3D planJointPath3D(std::span<const Joint3D> joints,
                                  std::span<const JointLimits3D> limits, std::span<const double> goal,
                                  const CollisionScene3D& scene, const PlanningSettings3D& settings,
                                  const Transform3D& base, std::stop_token cancellation) {
    if (cancellation.stop_requested()) return {.failure = Failure::Cancelled};
    validateLimits(joints, limits);
    if (goal.size() != joints.size() ||
        !std::all_of(goal.begin(), goal.end(), [](double value) { return std::isfinite(value); }))
        throw std::invalid_argument("Spatial joint-space goal must have one finite angle per joint");
    JointSearch search{detail::CollisionContext3D(joints, scene, base, cancellation), limits, cancellation};
    const auto start = anglesOf(joints);
    if (const auto failure = search.checkStart(start); failure != Failure::None)
        return {.failure = failure};
    if (!search.withinLimits(goal)) return {.failure = Failure::GoalOutOfLimits};
    if (!search.collision.clear(goal))
        return {.failure = search.cancelled() ? Failure::Cancelled : Failure::GoalInCollision};

    const JointAngles end(goal.begin(), goal.end());
    auto path = search.direct(start, end);
    if (path.empty()) path = search.detour(start, end, settings.maxRrtIterations);
    if (search.cancelled()) return {.failure = Failure::Cancelled};
    if (path.empty()) return {.failure = Failure::PathSearchExhausted};
    return {std::move(path)};
}

PlannedJointPath3D planPositionPath3D(std::span<const Joint3D> joints,
                                     std::span<const JointLimits3D> limits, Vec3 goal,
                                     const CollisionScene3D& scene, const PlanningSettings3D& settings,
                                     const Transform3D& base, std::stop_token cancellation) {
    return planCartesian(joints, limits, goal, nullptr, scene, settings, base, cancellation);
}

PlannedJointPath3D planPosePath3D(std::span<const Joint3D> joints,
                                 std::span<const JointLimits3D> limits, const Transform3D& goal,
                                 const CollisionScene3D& scene, const PlanningSettings3D& settings,
                                 const Transform3D& base, std::stop_token cancellation) {
    return planCartesian(joints, limits, goal.translation(), &goal, scene, settings, base, cancellation);
}

} // namespace robotics::kinematics
