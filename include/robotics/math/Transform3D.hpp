#pragma once

#include "robotics/math/Vec3.hpp"

#include <array>

namespace robotics::math {

// Right-handed rigid transform mapping local coordinates into a parent frame.
class Transform3D {
public:
    constexpr Transform3D() noexcept = default; // identity

    // Throws std::invalid_argument if the offset is not finite.
    [[nodiscard]] static Transform3D fromTranslation(Vec3 offset);
    // The axis is normalized internally. Throws std::invalid_argument for a
    // zero or non-finite axis or a non-finite angle. Positive angles follow
    // the right-hand rule and are expressed in radians.
    [[nodiscard]] static Transform3D fromAxisAngle(Vec3 axis, double angle);

    [[nodiscard]] Vec3 translation() const noexcept { return translation_; }
    // A direction uses the rotation. A point also includes the translation.
    [[nodiscard]] Vec3 applyDirection(Vec3 direction) const noexcept;
    [[nodiscard]] Vec3 applyPoint(Vec3 point) const noexcept;

    // Shortest rotation from this orientation to target. The vector is in
    // the common parent frame and its length is the rotation angle in radians.
    // Either axis sign represents the same rotation at exactly pi.
    [[nodiscard]] Vec3 rotationVectorTo(const Transform3D& target) const;

    // parent * local applies local first, then parent.
    // Throws std::overflow_error if the composition is not finite.
    [[nodiscard]] Transform3D operator*(const Transform3D& local) const;

private:
    // Local x, y and z directions expressed in parent coordinates.
    std::array<Vec3, 3> basis_{{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
    Vec3 translation_{};
};

} // namespace robotics::math
