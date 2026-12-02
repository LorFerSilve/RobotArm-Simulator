#include "robotics/kinematics/PlanningScenario2D.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <variant>

namespace robotics::kinematics {
namespace {

namespace fs = std::filesystem;
constexpr std::string_view magic = "RARMPLAN2D";
constexpr std::size_t straightPassageVersion = 2;

// Keep the on-disk joint and settings order in one place. Binding every
// member makes a change to the input aggregates require a codec review.
auto jointValues(auto& joint, auto& limit) {
    auto& [length, angle, velocity, radius] = joint;
    auto& [lower, upper, speed, acceleration, straightPassage] = limit;
    return std::tie(length, angle, velocity, radius, lower, upper, speed, acceleration);
}

auto motionValues(auto& settings) {
    auto& [speed, acceleration, jointGap, linkGap, foldGap, targetGap, sceneGap,
           tolerance, jerk, object, task] = settings;
    return std::tie(speed, acceleration, jointGap, linkGap, foldGap, targetGap,
                    sceneGap, tolerance, jerk);
}

auto objectValues(auto& object) {
    auto& [shape, radius, width, height, clearance, toolLength] = object;
    return std::tie(radius, width, height, clearance, toolLength);
}

auto taskValues(auto& task) {
    auto& [angle, distance, tolerance] = task;
    return std::tie(angle, distance, tolerance);
}

void writeValues(std::ostream& out, const auto& row) {
    std::apply([&](const auto&... values) {
        if (!(std::isfinite(values) && ...))
            throw std::invalid_argument("Non-finite planning scenario value");
        ((out << ' ' << values), ...);
    }, row);
    out << '\n';
}

void readValues(std::istream& in, const auto& row) {
    std::apply([&](auto&... values) {
        if (!(in >> ... >> values) || !(std::isfinite(values) && ...))
            throw std::runtime_error("Malformed planning scenario values");
    }, row);
}

std::string readWord(std::istream& in) {
    std::string word;
    if (!(in >> std::setw(32) >> word))
        throw std::runtime_error("Truncated planning scenario");
    return word;
}

void expect(std::istream& in, std::string_view label) {
    if (readWord(in) != label)
        throw std::runtime_error("Expected planning scenario field " + std::string(label));
}

std::size_t readCount(std::istream& in) {
    const auto word = readWord(in);
    std::size_t value{};
    const auto [end, error] = std::from_chars(word.data(), word.data() + word.size(), value);
    if (error != std::errc{} || end != word.data() + word.size())
        throw std::runtime_error("Invalid planning scenario count or version");
    return value;
}

void writeScenario(std::ostream& out, const PlanningScenario2D& scenario) {
    const bool includeStraightPassage = std::any_of(scenario.limits.begin(), scenario.limits.end(),
        [](const JointLimits2D& limit) { return limit.allowStraightPassage; });
    out << magic << ' ' << (includeStraightPassage ? straightPassageVersion : 1)
        << "\nJOINTS " << scenario.joints.size() << '\n';
    for (std::size_t i = 0; i < scenario.joints.size(); ++i) {
        out << "J";
        const auto& limits = scenario.limits[i];
        const auto values = jointValues(scenario.joints[i], limits);
        if (includeStraightPassage)
            writeValues(out, std::tuple_cat(values, std::tie(limits.allowStraightPassage)));
        else
            writeValues(out, values);
    }

    out << "SETTINGS";
    writeValues(out, motionValues(scenario.settings));
    out << "TARGET";
    writeValues(out, std::tie(scenario.target.x, scenario.target.y));

    if (const auto& object = scenario.settings.targetObject) {
        out << "TARGET_OBJECT ";
        switch (object->shape) {
        case TargetShape2D::Circle: out << 'C'; break;
        case TargetShape2D::Rectangle: out << 'B'; break;
        default: throw std::invalid_argument("Unknown target object shape");
        }
        writeValues(out, objectValues(*object));
    } else {
        out << "TARGET_OBJECT N\n";
    }

    if (const auto& task = scenario.settings.toolTask) {
        out << "TOOL_TASK T";
        writeValues(out, taskValues(*task));
    } else {
        out << "TOOL_TASK N\n";
    }

    out << "OBSTACLES " << scenario.obstacles.size() << '\n';
    for (const auto& obstacle : scenario.obstacles) {
        if (const auto* circle = std::get_if<geometry::Circle2D>(&obstacle)) {
            out << "C";
            writeValues(out, std::tie(circle->center.x, circle->center.y, circle->radius));
        } else {
            const auto& box = std::get<geometry::Box2D>(obstacle);
            out << "B";
            writeValues(out, std::tie(box.center.x, box.center.y, box.halfWidth, box.halfHeight));
        }
    }
}

void readTarget(std::istream& in, PlanningScenario2D& scenario) {
    expect(in, "TARGET");
    readValues(in, std::tie(scenario.target.x, scenario.target.y));
    expect(in, "TARGET_OBJECT");
    const auto shape = readWord(in);
    if (shape == "C" || shape == "B") {
        auto& object = scenario.settings.targetObject.emplace();
        object.shape = shape == "C" ? TargetShape2D::Circle : TargetShape2D::Rectangle;
        readValues(in, objectValues(object));
    } else if (shape != "N") {
        throw std::runtime_error("Unknown planning scenario target shape");
    }
    expect(in, "TOOL_TASK");
    const auto kind = readWord(in);
    if (kind == "T") {
        readValues(in, taskValues(scenario.settings.toolTask.emplace()));
    } else if (kind != "N") {
        throw std::runtime_error("Unknown planning scenario tool task");
    }
}

geometry::Obstacle2D readObstacle(std::istream& in) {
    const auto shape = readWord(in);
    if (shape == "C") {
        geometry::Circle2D circle{};
        readValues(in, std::tie(circle.center.x, circle.center.y, circle.radius));
        return circle;
    }
    if (shape == "B") {
        geometry::Box2D box{};
        readValues(in, std::tie(box.center.x, box.center.y, box.halfWidth, box.halfHeight));
        return box;
    }
    throw std::runtime_error("Unknown planning scenario obstacle shape");
}

fs::path reserveTempDirectory(const fs::path& destination) {
    for (int attempt = 0; attempt < 64; ++attempt) {
        auto temporary = destination;
        temporary += ".tmp-" + std::to_string(attempt);
        std::error_code error;
        if (fs::create_directory(temporary, error)) return temporary;
        if (error && error != std::errc::file_exists)
            throw fs::filesystem_error("Could not stage planning scenario", temporary, error);
    }
    throw std::runtime_error("Could not reserve a temporary planning scenario file");
}

} // namespace

PlannedJointPath2D planJointPath2D(const PlanningScenario2D& scenario,
                                   std::stop_token cancellation) {
    return planJointPath2D(scenario.joints, scenario.limits, scenario.target,
                           scenario.settings, scenario.obstacles, cancellation);
}

void savePlanningScenario2D(const fs::path& path, const PlanningScenario2D& scenario) {
    if (scenario.joints.size() < 2 || scenario.joints.size() != scenario.limits.size())
        throw std::invalid_argument("Planning scenario needs at least two joints and matching limits");

    // Replace the previous capture only once its successor has been written
    // and closed. Each writer stages on the destination's filesystem.
    const auto directory = reserveTempDirectory(path);
    const auto temporary = directory / "scenario";
    try {
        std::ofstream out(temporary);
        if (!out) throw std::runtime_error("Could not open planning scenario for writing");
        out.imbue(std::locale::classic());
        out << std::setprecision(std::numeric_limits<double>::max_digits10);
        writeScenario(out, scenario);
        out.close();
        if (!out) throw std::runtime_error("Could not write planning scenario");
        fs::rename(temporary, path);
    } catch (...) {
        std::error_code ignored;
        fs::remove(temporary, ignored);
        fs::remove(directory, ignored);
        throw;
    }
    std::error_code ignored;
    fs::remove(directory, ignored);
}

PlanningScenario2D loadPlanningScenario2D(const fs::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Could not open planning scenario");
    in.imbue(std::locale::classic());
    const auto tag = readWord(in);
    const auto version = readCount(in);
    if (tag != magic || version < 1 || version > straightPassageVersion)
        throw std::runtime_error("Unsupported planning scenario format or version");

    PlanningScenario2D scenario;
    expect(in, "JOINTS");
    const auto jointCount = readCount(in);
    if (jointCount < 2)
        throw std::runtime_error("Planning scenario requires at least two joints");
    // Grow only for successfully read records, keeping allocation tied to
    // file contents even if a malformed file declares a huge count.
    for (std::size_t i = 0; i < jointCount; ++i) {
        expect(in, "J");
        Joint2D joint{};
        JointLimits2D limit{};
        readValues(in, jointValues(joint, limit));
        if (version == straightPassageVersion)
            readValues(in, std::tie(limit.allowStraightPassage));
        scenario.joints.push_back(joint);
        scenario.limits.push_back(limit);
    }
    expect(in, "SETTINGS");
    readValues(in, motionValues(scenario.settings));
    readTarget(in, scenario);
    expect(in, "OBSTACLES");
    const auto obstacleCount = readCount(in);
    for (std::size_t i = 0; i < obstacleCount; ++i)
        scenario.obstacles.push_back(readObstacle(in));

    in >> std::ws;
    if (!in.eof() || in.bad()) throw std::runtime_error("Unexpected trailing scenario data");
    return scenario;
}

} // namespace robotics::kinematics
