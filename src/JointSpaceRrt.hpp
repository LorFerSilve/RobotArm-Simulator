#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <random>
#include <span>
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

template <typename AngleRange>
void sampleUniformAngles(JointAngles& sample, std::mt19937& rng, const AngleRange& angleRange) {
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    for (std::size_t i = 0; i < sample.size(); ++i) {
        const auto [low, high] = angleRange(i);
        sample[i] = std::lerp(low, high, unit(rng));
    }
}

// Every third iteration uses the first full-range draw. For the other turns,
// look for a preferred sample with bounded extra draws and keep the first as fallback.
template <typename Draw, typename Preferred>
void samplePreferredAngles(JointAngles& sample, JointAngles& proposal, std::size_t iteration,
                           const Draw& draw, const Preferred& preferred) {
    draw(sample);
    if (iteration % 3 == 2 || preferred(sample)) return;
    constexpr int extraProposals = 3;
    for (int attempt = 0; attempt < extraProposals; ++attempt) {
        draw(proposal);
        if (!preferred(proposal)) continue;
        sample.swap(proposal);
        return;
    }
}

// Keep both trees across search turns. The edge policy checks goal-side edges
// in execution order. Each iteration grows one sample and attempts to connect.
class JointRrtSearch {
public:
    JointRrtSearch(const JointAngles& start, const JointAngles& goal)
        : fromStart_{{start, noRrtNode}}, fromGoal_{{goal, noRrtNode}} {}

    template <typename Sample, typename Edge, typename Cancelled>
    std::vector<JointAngles> advance(std::mt19937& rng, std::size_t& remainingIterations,
                                     const Sample& sampleAngles, const Edge& edge,
                                     const Cancelled& cancelled) {
        const auto extend = [&](std::vector<RrtNode>& tree, const JointAngles& target, bool forward) {
            const auto index = nearest(tree, target);
            const auto& from = tree[index].angles;
            auto next = steer(from, target);
            if (distanceSquared(from, next) < 1e-12 || !edge(from, next, forward)) return noRrtNode;
            tree.push_back({std::move(next), index});
            return tree.size() - 1;
        };

        while (remainingIterations > 0) {
            if (cancelled()) return {};
            --remainingIterations;
            const auto iteration = iteration_++;
            const bool forward = iteration % 2 == 0;
            auto& growing = forward ? fromStart_ : fromGoal_;
            auto& matching = forward ? fromGoal_ : fromStart_;
            JointAngles sample(fromStart_.front().angles.size());
            sampleAngles(sample, rng, iteration);
            // Start with a sampled branch even when an alternate direct edge is clear.
            if (iteration > 0 && iteration % 9 == 0) sample = matching.front().angles;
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

private:
    std::vector<RrtNode> fromStart_;
    std::vector<RrtNode> fromGoal_;
    std::size_t iteration_{};
};

template <typename AngleRange, typename Edge, typename Cancelled>
std::vector<JointAngles> connectJointPath(const JointAngles& start, const JointAngles& goal,
                                         std::mt19937& rng, std::size_t iterations,
                                         AngleRange angleRange, Edge edge, Cancelled cancelled) {
    const auto sample = [&](JointAngles& angles, std::mt19937& random, std::size_t) {
        sampleUniformAngles(angles, random, angleRange);
    };
    return JointRrtSearch(start, goal).advance(rng, iterations, sample, edge, cancelled);
}

struct RrtSearchBudget {
    std::size_t totalIterations;
    std::size_t iterationsPerSearch;
    std::size_t iterationsPerTurn;
    std::size_t variantsPerGoal;
};

// Return the unused growth iterations so a caller can reuse them later.
template <typename Sample, typename Edge, typename Cancelled, typename Consider>
std::size_t connectJointPaths(const JointAngles& start, std::span<const JointAngles> goals,
                              std::mt19937& rng, RrtSearchBudget budget, Sample sampleAngles,
                              Edge edge, Cancelled cancelled, Consider consider) {
    if (budget.totalIterations == 0 || cancelled()) return budget.totalIterations;
    struct PendingSearch {
        JointRrtSearch search;
        std::size_t remaining;
    };
    std::vector<PendingSearch> searches;
    for (std::size_t variant = 0; variant < budget.variantsPerGoal; ++variant)
        for (const auto& goal : goals)
            searches.push_back({JointRrtSearch(start, goal), budget.iterationsPerSearch});

    while (!searches.empty() && budget.totalIterations > 0) {
        const auto fairShare = std::max<std::size_t>(1, budget.totalIterations / searches.size());
        for (auto& pending : searches) {
            const auto turn = std::min({budget.totalIterations, budget.iterationsPerTurn,
                                        pending.remaining, fairShare});
            if (turn == 0 || cancelled()) return budget.totalIterations;
            auto unused = turn;
            auto path = pending.search.advance(rng, unused, sampleAngles, edge, cancelled);
            budget.totalIterations -= turn - unused;
            pending.remaining -= turn - unused;
            if (cancelled()) return budget.totalIterations;
            if (!path.empty()) {
                pending.remaining = 0;
                if (consider(std::move(path))) return budget.totalIterations;
            }
        }
        std::erase_if(searches, [](const PendingSearch& pending) { return pending.remaining == 0; });
    }
    return budget.totalIterations;
}

} // namespace robotics::kinematics::detail
