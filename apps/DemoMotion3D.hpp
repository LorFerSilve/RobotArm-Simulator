#pragma once

#include "robotics/kinematics/JointTrajectory3D.hpp"
#include "robotics/math/Vec3.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <stdexcept>
#include <utility>

namespace robotarm::demo {

class DemoMotion3D {
public:
    struct PlanRequest {
        std::array<double, 3> start;
        robotics::math::Vec3 target;
    };

    DemoMotion3D(std::array<double, 3> start, robotics::math::Vec3 target)
        : angles_(start), target_(target) {}

    [[nodiscard]] const std::array<double, 3>& angles() const noexcept { return angles_; }
    [[nodiscard]] robotics::math::Vec3 target() const noexcept { return target_; }
    [[nodiscard]] bool moving() const noexcept {
        return trajectory_ && elapsed_ < trajectory_->duration();
    }
    [[nodiscard]] bool stopping() const noexcept { return stopTime_.has_value(); }
    [[nodiscard]] bool planning() const noexcept { return planning_; }

    [[nodiscard]] bool selectTarget(robotics::math::Vec3 point) {
        if ((point - target_).length() == 0.0) return false;
        target_ = point;
        if (moving()) {
            // Finish the current certified edge at its existing rest point.
            const auto times = trajectory_->waypointTimes();
            stopTime_ = *std::lower_bound(times.begin(), times.end(), elapsed_);
            planQueued_ = true;
        } else {
            trajectory_.reset();
            planQueued_ = planQueued_ || planning_;
        }
        return true;
    }

    void startOrReplay() {
        if (moving() || planning_) return;
        if (trajectory_) {
            elapsed_ = 0.0;
            trajectory_->sample(elapsed_, angles_);
        } else {
            planQueued_ = true;
        }
    }

    void advance(double dt) {
        if (!moving()) return;
        const double end = stopTime_.value_or(trajectory_->duration());
        elapsed_ = std::min(elapsed_ + dt, end);
        trajectory_->sample(elapsed_, angles_);
        if (stopTime_ && elapsed_ == end) {
            trajectory_.reset();
            stopTime_.reset();
        }
    }

    [[nodiscard]] std::optional<PlanRequest> takePlanRequest() {
        if (!planQueued_ || planning_ || moving()) return std::nullopt;
        planQueued_ = false;
        planning_ = true;
        return PlanRequest{angles_, target_};
    }

    // Only one request is outstanding, so a queued goal supersedes its result.
    [[nodiscard]] bool finishPlanning() noexcept {
        const bool current = planning_ && !planQueued_;
        planning_ = false;
        return current;
    }

    void useTrajectory(robotics::kinematics::JointTrajectory3D route) {
        auto start = angles_;
        route.sample(0.0, start);
        if (moving() || planning_ || planQueued_ || start != angles_)
            throw std::logic_error("Planned start does not match the current settled pose and goal request");
        trajectory_.emplace(std::move(route));
        elapsed_ = 0.0;
    }

    [[nodiscard]] std::optional<double> progress() const noexcept {
        if (!trajectory_ || stopTime_) return std::nullopt;
        return moving() ? elapsed_ / trajectory_->duration() : 1.0;
    }

private:
    std::array<double, 3> angles_;
    robotics::math::Vec3 target_;
    std::optional<robotics::kinematics::JointTrajectory3D> trajectory_;
    double elapsed_{};
    std::optional<double> stopTime_;
    bool planQueued_{};
    bool planning_{};
};

} // namespace robotarm::demo
