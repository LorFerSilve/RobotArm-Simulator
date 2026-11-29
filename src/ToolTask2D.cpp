#include "robotics/kinematics/ToolTask2D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robotics::kinematics {
namespace {
constexpr double fullTurn = 2.0 * std::numbers::pi;

bool finite(math::Vec2 point) noexcept {
    return std::isfinite(point.x) && std::isfinite(point.y);
}
} // namespace

math::Vec2 ToolFrame2D::forward() const noexcept {
    return {std::cos(angle), std::sin(angle)};
}

math::Vec2 ToolFrame2D::toWorld(math::Vec2 local) const noexcept {
    const auto x = forward();
    return position + x * local.x + math::Vec2{-x.y, x.x} * local.y;
}

ToolFrame2D toolFrame2D(std::span<const math::Vec2> jointPositions) {
    if (jointPositions.size() < 2)
        throw std::invalid_argument("Tool frame requires a terminal link");
    const auto tip = jointPositions.back();
    const auto direction = tip - jointPositions[jointPositions.size() - 2];
    if (!finite(tip) || !finite(direction) || (direction.x == 0.0 && direction.y == 0.0))
        throw std::invalid_argument("Invalid terminal link for the tool frame");
    return {tip, std::atan2(direction.y, direction.x)};
}

double toolAngleError2D(double desired, double actual) noexcept {
    return std::remainder(std::remainder(desired, fullTurn) -
                          std::remainder(actual, fullTurn), fullTurn);
}

ToolGoal2D resolveToolGoal2D(math::Vec2 target, const ToolTask2D& task,
                            const std::optional<TargetObject2D>& object) {
    if (!finite(target) || !std::isfinite(task.angle) ||
        !std::isfinite(task.approachDistance) || task.approachDistance < 0.0 ||
        !std::isfinite(task.angleTolerance) || task.angleTolerance <= 0.0 ||
        task.angleTolerance > std::numbers::pi)
        throw std::invalid_argument("Invalid tool target position, angle or tolerance");

    ToolGoal2D goal{{target, std::remainder(task.angle, fullTurn)},
                    task.approachDistance, task.angleTolerance};
    if (!goal.isApproach()) return goal;
    if (!object || !validTargetObject2D(*object) || object->toolLength <= 0.0)
        throw std::invalid_argument("A surface approach requires a solid target and a tool section");

    const auto direction = goal.frame.forward();
    double distanceToSurface = object->radius;
    if (object->shape == TargetShape2D::Rectangle) {
        const auto hitFace = [](double component, double extent) {
            return component == 0.0 ? std::numeric_limits<double>::infinity() :
                                      extent / std::abs(component);
        };
        distanceToSurface = std::min(hitFace(direction.x, object->halfWidth),
                                     hitFace(direction.y, object->halfHeight));
    }
    goal.frame.position = target - direction * distanceToSurface;
    if (!finite(goal.frame.position) || !finite(goal.standOff()))
        throw std::invalid_argument("Tool approach exceeds finite coordinates");
    return goal;
}

} // namespace robotics::kinematics
