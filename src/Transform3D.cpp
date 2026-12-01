#include "robotics/math/Transform3D.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace robotics::math {

Transform3D Transform3D::fromTranslation(Vec3 offset) {
    if (!offset.isFinite())
        throw std::invalid_argument("Translation must be finite");
    Transform3D result;
    result.translation_ = offset;
    return result;
}

Transform3D Transform3D::fromAxisAngle(Vec3 axis, double angle) {
    if (!std::isfinite(angle))
        throw std::invalid_argument("Rotation angle must be finite");
    const Vec3 unit = axis.normalized();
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

Vec3 Transform3D::rotationVectorTo(const Transform3D& target) const {
    // Columns of R_target * R_current^T. Translations are independent.
    Vec3 x{}, y{}, z{};
    for (std::size_t i = 0; i < basis_.size(); ++i) {
        x = x + target.basis_[i] * basis_[i].x;
        y = y + target.basis_[i] * basis_[i].y;
        z = z + target.basis_[i] * basis_[i].z;
    }
    if (!x.isFinite() || !y.isFinite() || !z.isFinite())
        throw std::overflow_error("Relative rotation is not finite");

    const double cosine = std::clamp((x.x + y.y + z.z - 1.0) * 0.5, -1.0, 1.0);
    const Vec3 skew = Vec3{y.z - z.y, z.x - x.z, x.y - y.x} * 0.5;
    const double sine = skew.length();
    if (!std::isfinite(sine))
        throw std::overflow_error("Relative rotation is not finite");
    const double angle = std::atan2(sine, cosine);
    if (cosine >= -0.9999)
        return sine == 0.0 ? Vec3{} : skew * (angle / sine);

    // Near pi, recover the axis from the dominant column of the symmetric
    // part after removing cos(angle) * I. The skew only resolves its sign.
    const double xy = (x.y + y.x) * 0.5;
    const double yz = (y.z + z.y) * 0.5;
    const double zx = (z.x + x.z) * 0.5;
    Vec3 axis;
    if (x.x >= y.y && x.x >= z.z)
        axis = {x.x - cosine, xy, zx};
    else if (y.y >= z.z)
        axis = {xy, y.y - cosine, yz};
    else
        axis = {zx, yz, z.z - cosine};

    const Vec3 unit = axis.normalized();
    return unit * (unit.dot(skew) < 0.0 ? -angle : angle);
}

Transform3D Transform3D::operator*(const Transform3D& local) const {
    Transform3D result;
    result.translation_ = applyPoint(local.translation_);
    if (!result.translation_.isFinite())
        throw std::overflow_error("Composed translation must be finite");
    for (std::size_t i = 0; i < result.basis_.size(); ++i) {
        result.basis_[i] = applyDirection(local.basis_[i]);
        if (!result.basis_[i].isFinite())
            throw std::overflow_error("Composed rotation must be finite");
    }
    return result;
}

} // namespace robotics::math
