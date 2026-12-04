#pragma once

namespace robotics::kinematics::detail {

// Monotonic rest-to-rest progress for normalized time u in [0, 1].
inline constexpr double quinticMaxRate = 1.875;

constexpr double quinticProgress(double u) {
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

constexpr double quinticRate(double u) {
    return 30.0 * u * u * (1.0 - u) * (1.0 - u);
}

} // namespace robotics::kinematics::detail
