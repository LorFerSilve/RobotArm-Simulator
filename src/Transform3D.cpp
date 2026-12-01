#include "robotics/math/Transform3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace robotics::math {
namespace {

bool finite(Vec3 vector) noexcept {
    return std::isfinite(vector.x) && std::isfinite(vector.y) && std::isfinite(vector.z);
}

} // namespace

Transform3D Transform3D::fromTranslation(Vec3 offset) {
    if (!finite(offset))
        throw std::invalid_argument("Translation must be finite");
    Transform3D result;
    result.translation_ = offset;
    return result;
}

Transform3D Transform3D::fromAxisAngle(Vec3 axis, double angle) {
    if (!finite(axis) || !std::isfinite(angle))
        throw std::invalid_argument("Rotation axis and angle must be finite");
    const double scale = std::max({std::abs(axis.x), std::abs(axis.y), std::abs(axis.z)});
    if (scale == 0.0)
        throw std::invalid_argument("Rotation axis must be nonzero");

    // Scale before taking the norm so that very large or small finite axes
    // can be normalized without overflowing or losing their direction.
    const Vec3 scaled{axis.x / scale, axis.y / scale, axis.z / scale};
    const Vec3 unit = scaled * (1.0 / scaled.length());
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);

    Transform3D result;
    for (Vec3& direction : result.basis_) {
        // Rodrigues' formula applied to each coordinate axis.
        direction = direction * cosine + unit.cross(direction) * sine +
                    unit * ((1.0 - cosine) * unit.dot(direction));
    }
    return result;
}

Vec3 Transform3D::applyDirection(Vec3 direction) const noexcept {
    return basis_[0] * direction.x + basis_[1] * direction.y + basis_[2] * direction.z;
}

Vec3 Transform3D::applyPoint(Vec3 point) const noexcept {
    return applyDirection(point) + translation_;
}

Transform3D Transform3D::operator*(const Transform3D& local) const {
    Transform3D result;
    result.translation_ = applyPoint(local.translation_);
    if (!finite(result.translation_))
        throw std::overflow_error("Composed translation must be finite");
    for (std::size_t i = 0; i < result.basis_.size(); ++i) {
        result.basis_[i] = applyDirection(local.basis_[i]);
        if (!finite(result.basis_[i]))
            throw std::overflow_error("Composed rotation must be finite");
    }
    return result;
}

} // namespace robotics::math
