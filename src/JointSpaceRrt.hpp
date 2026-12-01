#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace robotics::kinematics::detail {

using JointAngles = std::vector<double>;

inline double distanceSquared(const JointAngles& a, const JointAngles& b) {
    double sum = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
        sum += (a[i] - b[i]) * (a[i] - b[i]);
    return sum;
}

constexpr std::size_t noRrtNode = std::numeric_limits<std::size_t>::max();

struct RrtNode {
    JointAngles angles;
    std::size_t parent;
};

inline std::size_t nearest(const std::vector<RrtNode>& tree, const JointAngles& angles) {
    double best = std::numeric_limits<double>::infinity();
    std::size_t nearestNode = 0;
    for (std::size_t i = 0; i < tree.size(); ++i) {
        const double distance = distanceSquared(tree[i].angles, angles);
        if (distance < best) {
            best = distance;
            nearestNode = i;
        }
    }
    return nearestNode;
}

inline JointAngles steer(const JointAngles& from, const JointAngles& to) {
    constexpr double searchStep = 0.32;
    const double distance = std::sqrt(distanceSquared(from, to));
    if (distance <= searchStep) return to;
    const double scale = searchStep / distance;
    JointAngles next(from.size());
    for (std::size_t i = 0; i < next.size(); ++i)
        next[i] = std::lerp(from[i], to[i], scale);
    return next;
}

inline std::vector<JointAngles> trace(const std::vector<RrtNode>& tree, std::size_t index) {
    std::vector<JointAngles> path;
    for (; index != noRrtNode; index = tree[index].parent) path.push_back(tree[index].angles);
    std::reverse(path.begin(), path.end());
    return path;
}

// Bidirectional search in joint space. The caller supplies the edge policy
// for each tree so a goal-side edge can be checked in execution order.
template <typename AngleRange, typename Edge, typename Cancelled>
std::vector<JointAngles> connectJointPath(const JointAngles& start, const JointAngles& goal,
                                         std::mt19937& rng, std::size_t iterations,
                                         AngleRange angleRange, Edge edge, Cancelled cancelled) {
    std::vector<RrtNode> fromStart{{start, noRrtNode}};
    std::vector<RrtNode> fromGoal{{goal, noRrtNode}};
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const auto extend = [&](std::vector<RrtNode>& tree, const JointAngles& target, bool forward) {
        const auto index = nearest(tree, target);
        const auto& from = tree[index].angles;
        auto next = steer(from, target);
        if (distanceSquared(from, next) < 1e-12 || !edge(from, next, forward)) return noRrtNode;
        tree.push_back({std::move(next), index});
        return tree.size() - 1;
    };

    for (std::size_t iteration = 0; iteration < iterations; ++iteration) {
        if (cancelled()) return {};
        const bool forward = iteration % 2 == 0;
        auto& growing = forward ? fromStart : fromGoal;
        auto& matching = forward ? fromGoal : fromStart;
        JointAngles sample(start.size());
        for (std::size_t i = 0; i < sample.size(); ++i) {
            const auto [low, high] = angleRange(i);
            sample[i] = std::lerp(low, high, unit(rng));
        }
        // Start with a sampled branch even when an alternate direct edge is clear.
        if (iteration > 0 && iteration % 9 == 0) sample = forward ? goal : start;
        const auto grown = extend(growing, sample, forward);
        if (grown == noRrtNode) continue;
        const auto& destination = growing[grown].angles;
        for (int attempt = 0; attempt < 80; ++attempt) {
            if (cancelled()) return {};
            const auto newer = extend(matching, destination, !forward);
            if (newer == noRrtNode) break;
            const auto& endpoint = matching[newer].angles;
            if (distanceSquared(endpoint, destination) < 1e-10) {
                const auto& bridgeStart = forward ? destination : endpoint;
                const auto& bridgeEnd = forward ? endpoint : destination;
                if (bridgeStart != bridgeEnd && !edge(bridgeStart, bridgeEnd, true)) break;
                auto prefix = forward ? trace(growing, grown) : trace(matching, newer);
                auto suffix = forward ? trace(matching, newer) : trace(growing, grown);
                std::reverse(suffix.begin(), suffix.end());
                const auto first = bridgeStart == bridgeEnd ? suffix.begin() + 1 : suffix.begin();
                prefix.insert(prefix.end(), first, suffix.end());
                return prefix;
            }
        }
    }
    return {};
}

} // namespace robotics::kinematics::detail
