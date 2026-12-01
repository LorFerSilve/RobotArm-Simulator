#include "robotics/kinematics/InverseKinematics3D.hpp"

#include "BoundedIK3D.hpp"

#include "robotics/kinematics/ForwardKinematics3D.hpp"
#include "robotics/kinematics/Jacobian3D.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace robotics::kinematics {
namespace {

using math::Transform3D;
using math::Vec3;
using TaskVector = std::array<double, 6>;
using TaskMatrix = std::array<TaskVector, 6>;

struct PoseError {
    Vec3 translation;
    Vec3 rotation;
    double distance;
    double angle;
    double weightedNorm;
};

bool positiveFinite(double value) {
    return std::isfinite(value) && value > 0.0;
}

PoseError measureError(const Transform3D& current, Vec3 target,
                       const Transform3D* orientation, double orientationWeight) {
    const Vec3 translation = target - current.translation();
    const Vec3 rotation = orientation ? current.rotationVectorTo(*orientation) : Vec3{};
    const double distance = translation.length();
    const double angle = rotation.length();
    const double weightedNorm = std::hypot(distance, orientationWeight * angle);
    if (!std::isfinite(weightedNorm))
        throw std::overflow_error("Spatial IK error is not finite");
    return {translation, rotation, distance, angle, weightedNorm};
}

TaskVector taskVector(Vec3 linear, Vec3 angular, double orientationWeight) {
    angular = angular * orientationWeight;
    return {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
}

// Factor the symmetric positive definite task matrix in its lower triangle.
// Only 3 or 6 task dimensions are needed, regardless of the joint count.
void solveCholesky(TaskMatrix& matrix, TaskVector& rhs, std::size_t rows) {
    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j <= i; ++j) {
            double entry = matrix[i][j];
            for (std::size_t k = 0; k < j; ++k)
                entry -= matrix[i][k] * matrix[j][k];
            if (i == j) {
                if (!positiveFinite(entry))
                    throw std::overflow_error("Spatial IK normal matrix is numerically singular");
                matrix[i][i] = std::sqrt(entry);
            } else {
                matrix[i][j] = entry / matrix[j][j];
            }
        }
    }

    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < i; ++j)
            rhs[i] -= matrix[i][j] * rhs[j];
        rhs[i] /= matrix[i][i];
    }
    for (std::size_t remaining = rows; remaining > 0; --remaining) {
        const std::size_t i = remaining - 1;
        for (std::size_t j = i + 1; j < rows; ++j)
            rhs[i] -= matrix[j][i] * rhs[j];
        rhs[i] /= matrix[i][i];
        if (!std::isfinite(rhs[i]))
            throw std::overflow_error("Spatial IK normal equation solution is not finite");
    }
}

double dampedStep(std::span<const JacobianColumn3D> jacobian, const PoseError& error,
                  double orientationWeight, double damping, std::size_t rows,
                  std::span<double> step) {
    double largestColumnEntry = 0.0;
    for (const auto& column : jacobian) {
        const auto values = taskVector(column.linear, column.angular, orientationWeight);
        for (std::size_t i = 0; i < rows; ++i) {
            if (!std::isfinite(values[i]))
                throw std::overflow_error("Weighted spatial Jacobian is not finite");
            largestColumnEntry = std::max(largestColumnEntry, std::abs(values[i]));
        }
    }
    if (largestColumnEntry == 0.0) return 0.0;

    // Scale J, error and damping together before multiplying to keep the
    // normal matrix representable. This leaves the joint-space update intact.
    const double scale = std::max(largestColumnEntry, damping);
    const auto scaledColumn = [&](const JacobianColumn3D& spatial) {
        auto column = taskVector(spatial.linear, spatial.angular, orientationWeight);
        for (std::size_t i = 0; i < rows; ++i) column[i] /= scale;
        return column;
    };

    TaskMatrix normal{};
    for (const auto& spatial : jacobian) {
        const auto column = scaledColumn(spatial);
        for (std::size_t i = 0; i < rows; ++i)
            for (std::size_t j = 0; j <= i; ++j)
                normal[i][j] += column[i] * column[j];
    }
    double largestDiagonal = 0.0;
    for (std::size_t i = 0; i < rows; ++i)
        largestDiagonal = std::max(largestDiagonal, normal[i][i]);

    // Preserve regularization when the supplied damping would round away
    // on a large diagonal (including at rank-deficient configurations).
    const double scaledDamping = damping / scale;
    const double roundoffFloor = 32.0 * std::numeric_limits<double>::epsilon() * largestDiagonal;
    const double regularization = std::max(scaledDamping * scaledDamping, roundoffFloor);
    auto rhs = taskVector(error.translation, error.rotation, orientationWeight);
    for (std::size_t i = 0; i < rows; ++i) {
        normal[i][i] += regularization;
        rhs[i] /= scale;
    }
    solveCholesky(normal, rhs, rows);

    double peak = 0.0;
    for (std::size_t joint = 0; joint < jacobian.size(); ++joint) {
        const auto column = scaledColumn(jacobian[joint]);
        double update = 0.0;
        for (std::size_t i = 0; i < rows; ++i) update += column[i] * rhs[i];
        if (!std::isfinite(update))
            throw std::overflow_error("Spatial IK joint update is not finite");
        step[joint] = update;
        peak = std::max(peak, std::abs(update));
    }
    return peak;
}

} // namespace

IKResult3D detail::solveIK3D(std::span<const Joint3D> joints, Vec3 target,
                            const Transform3D* orientation, const IKSettings3D& settings,
                            const Transform3D& base, std::span<const JointLimits3D> limits,
                            std::stop_token cancellation) {
    if (joints.empty() || !target.isFinite() || !positiveFinite(settings.positionTolerance) ||
        !positiveFinite(settings.damping) || !positiveFinite(settings.maxJointStep) ||
        settings.maxIterations == 0 ||
        (orientation && (!positiveFinite(settings.orientationTolerance) ||
                         !positiveFinite(settings.orientationWeight)))) {
        throw std::invalid_argument("Invalid spatial IK target, settings, or empty robot arm");
    }

    const double weight = orientation ? settings.orientationWeight : 0.0;
    const std::size_t rows = orientation ? 6 : 3;
    const auto withinTolerance = [&](const PoseError& error) {
        return error.distance <= settings.positionTolerance &&
               (!orientation || error.angle <= settings.orientationTolerance);
    };
    std::vector<Joint3D> trialArm(joints.begin(), joints.end());
    auto frames = forwardKinematics3D(trialArm, base);
    auto error = measureError(frames.back(), target, orientation, weight);
    IKResult3D result;
    result.angles.reserve(joints.size());
    for (const auto& joint : joints) result.angles.push_back(joint.angle);
    result.status = IKStatus3D::IterationLimit;
    std::vector<double> step(joints.size());

    while (result.iterations < settings.maxIterations && !withinTolerance(error) &&
           !cancellation.stop_requested()) {
        auto jacobian = endEffectorJacobian3D(trialArm, frames);
        for (std::size_t i = 0; i < limits.size(); ++i)
            if (limits[i].minAngle == limits[i].maxAngle) jacobian[i] = {};
        double peak = dampedStep(jacobian, error, weight, settings.damping, rows, step);
        while (!limits.empty() && peak > 0.0 && !cancellation.stop_requested()) {
            bool removed = false;
            for (std::size_t i = 0; i < limits.size(); ++i) {
                if ((result.angles[i] == limits[i].minAngle && step[i] < 0.0) ||
                    (result.angles[i] == limits[i].maxAngle && step[i] > 0.0)) {
                    jacobian[i] = {};
                    removed = true;
                }
            }
            if (!removed) break;
            peak = dampedStep(jacobian, error, weight, settings.damping, rows, step);
        }
        ++result.iterations;
        if (peak == 0.0) {
            result.status = IKStatus3D::Stalled;
            break;
        }
        double scale = peak > settings.maxJointStep ? settings.maxJointStep / peak : 1.0;
        bool improved = false;
        for (int attempt = 0; attempt < 12 && !cancellation.stop_requested(); ++attempt) {
            for (std::size_t i = 0; i < trialArm.size(); ++i) {
                const double angle = result.angles[i] + scale * step[i];
                trialArm[i].angle = limits.empty() ? angle :
                    std::clamp(angle, limits[i].minAngle, limits[i].maxAngle);
                if (!std::isfinite(trialArm[i].angle))
                    throw std::overflow_error("Spatial IK joint angle is not finite");
            }
            auto trialFrames = forwardKinematics3D(trialArm, base);
            const auto trialError = measureError(trialFrames.back(), target, orientation, weight);
            if (withinTolerance(trialError) || trialError.weightedNorm < error.weightedNorm) {
                frames = std::move(trialFrames);
                error = trialError;
                for (std::size_t i = 0; i < trialArm.size(); ++i)
                    result.angles[i] = trialArm[i].angle;
                improved = true;
                break;
            }
            scale *= 0.5;
        }
        if (!improved) {
            result.status = IKStatus3D::Stalled;
            break;
        }
    }

    result.positionError = error.distance;
    result.orientationError = error.angle;
    if (withinTolerance(error)) result.status = IKStatus3D::Reached;
    return result;
}

IKResult3D solvePositionIK3D(std::span<const Joint3D> joints, Vec3 target,
                            const IKSettings3D& settings, const Transform3D& base) {
    return detail::solveIK3D(joints, target, nullptr, settings, base, {}, {});
}

IKResult3D solvePoseIK3D(std::span<const Joint3D> joints, const Transform3D& target,
                        const IKSettings3D& settings, const Transform3D& base) {
    return detail::solveIK3D(joints, target.translation(), &target, settings, base, {}, {});
}

} // namespace robotics::kinematics
