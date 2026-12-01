#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robotics::math {

struct Vec3 {
    double x{};
    double y{};
    double z{};

    [[nodiscard]] constexpr Vec3 operator+(const Vec3& other) const noexcept {
        return {x + other.x, y + other.y, z + other.z};
    }

    [[nodiscard]] constexpr Vec3 operator-(const Vec3& other) const noexcept {
        return {x - other.x, y - other.y, z - other.z};
    }

    [[nodiscard]] constexpr Vec3 operator*(double scalar) const noexcept {
        return {x * scalar, y * scalar, z * scalar};
    }

    [[nodiscard]] constexpr double dot(const Vec3& other) const noexcept {
        return x * other.x + y * other.y + z * other.z;
    }

    [[nodiscard]] constexpr Vec3 cross(const Vec3& other) const noexcept {
        return {y * other.z - z * other.y,
                z * other.x - x * other.z,
                x * other.y - y * other.x};
    }

    [[nodiscard]] double length() const {
        return std::hypot(x, y, z);
    }

    [[nodiscard]] bool isFinite() const noexcept {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }

    // Throws std::invalid_argument for a zero or non-finite vector.
    [[nodiscard]] Vec3 normalized() const {
        if (!isFinite())
            throw std::invalid_argument("Vector must be finite");
        const double scale = std::max({std::abs(x), std::abs(y), std::abs(z)});
        if (scale == 0.0)
            throw std::invalid_argument("Vector must be nonzero");

        // Scale first so the norm is representable for any finite direction.
        const Vec3 scaled{x / scale, y / scale, z / scale};
        return scaled * (1.0 / scaled.length());
    }
};

} // namespace robotics::math
