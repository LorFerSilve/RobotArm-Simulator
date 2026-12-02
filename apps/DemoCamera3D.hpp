#pragma once

#include "robotics/math/Vec3.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace robotarm::demo {

class DemoCamera3D {
public:
    robotics::math::Vec3 position{};
    static constexpr robotics::math::Vec3 up{0.0, 0.0, 1.0};

    [[nodiscard]] robotics::math::Vec3 forward() const {
        return {std::cos(pitch_) * std::cos(yaw_), std::cos(pitch_) * std::sin(yaw_),
                std::sin(pitch_)};
    }

    void focus() {
        position = {4.05, -4.0, 2.7};
        const auto direction = robotics::math::Vec3{0.91, 0.0, 0.55} - position;
        yaw_ = std::atan2(direction.y, direction.x);
        pitch_ = std::atan2(direction.z, std::hypot(direction.x, direction.y));
    }

    void look(double dx, double dy) {
        constexpr double sensitivity = 0.003;
        constexpr double maxPitch = 89.0 * std::numbers::pi / 180.0;
        yaw_ = std::remainder(yaw_ - dx * sensitivity, 2.0 * std::numbers::pi);
        pitch_ = std::clamp(pitch_ - dy * sensitivity, -maxPitch, maxPitch);
    }

    void move(double ahead, double across, double climb, double dt) {
        if (ahead == 0.0 && across == 0.0 && climb == 0.0) return;
        const auto direction = forward();
        const auto right = direction.cross(up).normalized();
        const auto movement = direction * ahead + right * across + up * climb;
        constexpr double metresPerSecond = 2.6;
        position = position + movement.normalized() * (metresPerSecond * dt);
    }

private:
    double yaw_{};
    double pitch_{};
};

} // namespace robotarm::demo
