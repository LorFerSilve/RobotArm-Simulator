#pragma once

#include "robotics/kinematics/TargetObject2D.hpp"

#include <numbers>
#include <optional>
#include <span>

namespace robotics::kinematics {

// The frame origin is the centreline tip. Local +x points outward along
// the terminal link and local +y is 90 degrees counterclockwise from it.
struct ToolFrame2D {
    math::Vec2 position{};
    double angle{}; // counterclockwise from world +x, radians

    [[nodiscard]] math::Vec2 forward() const noexcept;
    [[nodiscard]] math::Vec2 toWorld(math::Vec2 local) const noexcept;
};

[[nodiscard]] ToolFrame2D toolFrame2D(std::span<const math::Vec2> jointPositions);
[[nodiscard]] double toolAngleError2D(double desired, double actual) noexcept;

// Zero approach distance requests a pose at the supplied position. A
// positive distance requests a directed surface approach to a solid target.
struct ToolTask2D {
    double angle{};
    double approachDistance{}; // distance from stand-off to surface, metres
    double angleTolerance{std::numbers::pi / 180.0};
};

struct ToolGoal2D {
    ToolFrame2D frame{};
    double approachDistance{};
    double angleTolerance{std::numbers::pi / 180.0};

    [[nodiscard]] bool isApproach() const noexcept { return approachDistance > 0.0; }
    [[nodiscard]] math::Vec2 standOff() const noexcept {
        return frame.toWorld({-approachDistance, 0.0});
    }
};

// In approach mode, target is the centre of the solid. The contact frame
// is where the tool axis meets the near surface of the circle or rectangle.
[[nodiscard]] ToolGoal2D resolveToolGoal2D(
    math::Vec2 target, const ToolTask2D& task,
    const std::optional<TargetObject2D>& object);

} // namespace robotics::kinematics
