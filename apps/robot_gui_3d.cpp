#include "DemoCamera3D.hpp"
#include "DemoScene3D.hpp"
#include "robotics/kinematics/JointTrajectory3D.hpp"

#include <raylib.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <exception>
#include <future>
#include <optional>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <utility>
#include <variant>
#include <vector>

namespace {

using robotarm::demo::DemoCamera3D;
using robotarm::demo::DemoScene3D;
using robotarm::demo::cameraClimbInput;
using robotarm::demo::goalOnPlane;
using robotics::geometry::Sphere3D;
using robotics::kinematics::JointTrajectory3D;
using robotics::kinematics::PlannedJointPath3D;
using robotics::kinematics::PlanningFailure3D;
using robotics::kinematics::forwardKinematics3D;
using robotics::math::Transform3D;
using robotics::math::Vec3;

constexpr Color background{12, 19, 30, 255};
constexpr Color floorColor{19, 31, 46, 255};
constexpr Color gridColor{33, 48, 65, 255};
constexpr Color panel{19, 29, 42, 255};
constexpr Color border{48, 65, 82, 255};
constexpr Color textColor{233, 241, 247, 255};
constexpr Color secondary{173, 194, 212, 255};
constexpr Color accent{103, 221, 193, 255};
constexpr Color routeColor{98, 212, 173, 255};
constexpr Color obstacleColor{171, 83, 47, 255};
constexpr Color obstacleLines{244, 154, 96, 255};
constexpr Color linkColor{106, 175, 231, 255};
constexpr Color jointHousing{63, 117, 156, 255};
constexpr Color jointColor{203, 222, 241, 255};
constexpr int headerHeight = 62;
constexpr int footerHeight = 42;
constexpr Rectangle goalPanel{22, 82, 258, 153};

// Keep the core's right-handed coordinates and map its vertical axis to raylib Y.
Vector3 toView(Vec3 point) {
    return {static_cast<float>(point.x), static_cast<float>(point.z), -static_cast<float>(point.y)};
}

Vec3 fromView(Vector3 point) {
    return {point.x, -point.z, point.y};
}

int keyForLetter(char letter, int fallback) {
    for (int key = KEY_A; key <= KEY_Z; ++key) {
        const char* name = GetKeyName(key);
        if (name && name[0] != '\0' && name[1] == '\0' &&
            std::tolower(static_cast<unsigned char>(name[0])) == letter)
            return key;
    }
    return fallback;
}

struct CameraKeys {
    int forward = keyForLetter('z', KEY_W);
    int backward = keyForLetter('s', KEY_S);
    int left = keyForLetter('q', KEY_A);
    int right = keyForLetter('d', KEY_D);
    int down = keyForLetter('e', KEY_E);
    int up = keyForLetter('a', KEY_Q);
    int focus = keyForLetter('f', KEY_F);
};

void updateCamera(DemoCamera3D& camera, const CameraKeys& keys, double dt,
                  bool focused, bool& looking) {
    const bool hold = focused && IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
    if (hold && looking) {
        const auto delta = GetMouseDelta();
        camera.look(delta.x, delta.y);
    } else if (hold) {
        DisableCursor();
    } else if (looking) {
        EnableCursor();
    }
    looking = hold;
    if (!focused) return;

    const auto input = [](int positive, int negative) {
        return static_cast<int>(IsKeyDown(positive)) - static_cast<int>(IsKeyDown(negative));
    };
    const int climb = cameraClimbInput(IsKeyDown(keys.up), IsKeyDown(KEY_SPACE), IsKeyDown(keys.down));
    camera.move(input(keys.forward, keys.backward), input(keys.right, keys.left), climb, dt);
}

void drawGround() {
    constexpr auto halfSize = static_cast<float>(DemoScene3D::floorHalfSize);
    constexpr auto halfSteps = static_cast<int>(DemoScene3D::floorHalfSize * 2.0);
    DrawPlane({0.0F, -0.02F, 0.0F}, {halfSize * 2.0F, halfSize * 2.0F}, floorColor);
    for (int i = -halfSteps; i <= halfSteps; ++i) {
        const float at = i * 0.5F;
        const Color color = i % 2 == 0 ? gridColor : Color{27, 40, 55, 255};
        DrawLine3D({at, 0.0F, -halfSize}, {at, 0.0F, halfSize}, color);
        DrawLine3D({-halfSize, 0.0F, at}, {halfSize, 0.0F, at}, color);
    }
    DrawLine3D({0.0F, 0.005F, 0.0F}, {3.0F, 0.005F, 0.0F}, {157, 80, 82, 255});
    DrawLine3D({0.0F, 0.005F, 0.0F}, {0.0F, 0.005F, -3.0F}, {71, 118, 166, 255});
}

void drawCylinder(Vec3 from, Vec3 to, double fromRadius, double toRadius, int sides, Color color) {
    DrawCylinderEx(toView(from), toView(to), static_cast<float>(fromRadius),
                   static_cast<float>(toRadius), sides, color);
}

void drawArm(const DemoScene3D& scene, std::span<const Transform3D> frames) {
    const auto& radii = scene.collision.linkRadii;
    const auto base = frames[0].translation();
    const auto up = frames[0].applyDirection(scene.start[0].axis);
    const auto shoulder = frames[1].translation();
    const auto baseFoot = base + up * 0.065;
    const auto turntable = base + up * 0.14;
    drawCylinder(base, baseFoot, 0.98 * radii[0], 0.98 * radii[0], 32, jointHousing);
    drawCylinder(baseFoot, turntable, 0.83 * radii[0], 0.83 * radii[0], 32, jointColor);
    drawCylinder(turntable, shoulder, 0.75 * radii[0], 0.57 * radii[0], 24, jointHousing);

    // The marker is attached to the part of the base that turns with the shoulder.
    const auto marker = turntable + frames[1].applyDirection({0.69 * radii[0], 0.0, 0.0});
    drawCylinder(marker + up * 0.03, marker + up * 0.14,
                 0.09 * radii[0], 0.09 * radii[0], 8, accent);

    for (std::size_t i = 1; i < scene.start.size(); ++i) {
        const auto pivot = frames[i].translation();
        const auto shaftEnd = frames[i + 1].applyPoint({-0.045, 0.0, 0.0});
        const double radius = radii[i];
        drawCylinder(pivot, shaftEnd, 0.65 * radius, 0.51 * radius, 8, linkColor);

        // Joint axes are local to the parent frame. Keep each housing inside its link capsule.
        const auto axis = frames[i].applyDirection(scene.start[i].axis) * radius;
        drawCylinder(pivot - axis * 0.50, pivot + axis * 0.50, 0.80 * radius, 0.80 * radius, 24, jointHousing);
        drawCylinder(pivot - axis * 0.64, pivot + axis * 0.64, 0.64 * radius, 0.64 * radius, 24, jointColor);
        drawCylinder(pivot - axis * 0.74, pivot + axis * 0.74, 0.31 * radius, 0.31 * radius, 12, border);
    }

    const auto& tool = frames.back();
    const auto tip = tool.translation();
    const auto toolAxis = tool.applyDirection({1.0, 0.0, 0.0});
    drawCylinder(tip - toolAxis * 0.09, tip, 0.72 * radii.back(), 0.72 * radii.back(), 16, jointColor);
}

void drawScene(const DemoScene3D& scene, std::span<const Transform3D> frames,
               Vec3 target, std::optional<Vec3> candidate, std::span<const Vector3> trace) {
    drawGround();
    const auto& sphere = std::get<Sphere3D>(scene.collision.obstacles.front());
    const auto center = toView(sphere.center);
    const auto radius = static_cast<float>(sphere.radius);
    DrawSphereEx(center, radius, 24, 32, obstacleColor);
    DrawSphereWires(center, radius + 0.002F, 10, 14, obstacleLines);

    for (std::size_t i = 1; i < trace.size(); ++i)
        DrawLine3D(trace[i - 1], trace[i], routeColor);
    if (candidate && (*candidate - target).length() > 0.02) {
        const auto point = toView(*candidate);
        DrawLine3D({point.x, 0.0F, point.z}, point, Fade(accent, 0.4F));
        DrawSphereWires(point, 0.08F, 6, 8, Fade(accent, 0.65F));
    }
    const auto goal = toView(target);
    DrawLine3D({goal.x, 0.0F, goal.z}, goal, {72, 131, 118, 255});
    DrawSphereWires(goal, 0.12F, 8, 12, accent);
    DrawSphere(goal, 0.035F, accent);

    drawArm(scene, frames);
}

void button(Rectangle rect, const char* label, bool primary, bool enabled, Vector2 mouse) {
    Color fill = primary && enabled ? accent : border;
    if (enabled && CheckCollisionPointRec(mouse, rect))
        fill = primary ? Color{142, 236, 212, 255} : Color{63, 84, 104, 255};
    DrawRectangleRounded(rect, 0.22F, 6, fill);
    const Color labelColor = enabled ? (primary ? background : textColor) : secondary;
    DrawText(label, static_cast<int>(rect.x + (rect.width - MeasureText(label, 17)) * 0.5F),
             static_cast<int>(rect.y + (rect.height - 17.0F) * 0.5F), 17,
             labelColor);
}

void drawInterface(Rectangle plan, Rectangle focus, const char* action, const char* status,
                   Vec3 target, bool interactive, bool canPlan, Vector2 mouse,
                   std::optional<double> progress) {
    const int width = GetScreenWidth();
    const int height = GetScreenHeight();
    DrawRectangle(0, 0, width, headerHeight, panel);
    DrawLine(0, headerHeight - 1, width, headerHeight - 1, border);
    DrawText("RobotArm Simulator", 23, 18, 26, textColor);
    DrawText("3D", 292, 23, 18, accent);
    button(plan, action, true, canPlan, mouse);
    button(focus, "Focus  F", false, interactive, mouse);

    DrawRectangleRounded(goalPanel, 0.12F, 8, Fade(panel, 0.95F));
    DrawText("Goal", 37, 97, 20, textColor);
    DrawText(TextFormat("X %.2f   Y %.2f   Z %.2f m", target.x, target.y, target.z), 37, 124, 16, accent);
    DrawText(status, 37, 149, 16, textColor);
    DrawText("Left click  Place goal", 37, 177, 15, secondary);
    DrawText("Mouse wheel  Height", 37, 197, 15, secondary);
    if (progress) {
        DrawRectangleRounded({37, 220, 228, 5}, 0.8F, 4, border);
        DrawRectangleRounded({37, 220, static_cast<float>(228 * *progress), 5}, 0.8F, 4, accent);
    }

    DrawRectangle(0, height - footerHeight, width, footerHeight, panel);
    DrawLine(0, height - footerHeight, width, height - footerHeight, border);
    int x = 23;
    for (const char* label : {"Right mouse  Look", "Z/S  Forward/back", "Q/D  Strafe", "A/Space  Up", "E  Down"}) {
        DrawText(label, x, height - 27, 16, secondary);
        x += MeasureText(label, 16) + 32;
    }
}

const char* planningMessage(PlanningFailure3D failure) {
    switch (failure) {
    case PlanningFailure3D::StartOutOfLimits: return "Start outside joint limits";
    case PlanningFailure3D::GoalOutOfLimits: return "Goal outside joint limits";
    case PlanningFailure3D::StartInCollision: return "Start is in collision";
    case PlanningFailure3D::GoalInCollision: return "Goal is in collision";
    case PlanningFailure3D::IKSearchExhausted: return "No goal pose found";
    case PlanningFailure3D::PathSearchExhausted: return "No clear path found";
    case PlanningFailure3D::Cancelled: return "Planning cancelled";
    case PlanningFailure3D::None: return "No route available";
    }
    return "No route available";
}

} // namespace

int main() {
    const DemoScene3D scene;
    auto angles = scene.startAngles();
    auto target = scene.tipAt(scene.goal);
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1100, 700, "RobotArm Simulator - 3D");
    SetWindowMinSize(800, 520);
    SetTargetFPS(60);

    DemoCamera3D camera;
    camera.focus();
    CameraKeys keys;
    bool hadFocus = IsWindowFocused();
    bool looking = false;
    std::stop_source stopPlanning;
    std::future<PlannedJointPath3D> pendingPlan;
    std::optional<JointTrajectory3D> trajectory;
    std::vector<Vector3> trace;
    double elapsed = 0.0;
    const char* status = "Ready to plan";
    const auto stopped = [&] { return !trajectory || elapsed >= trajectory->duration(); };
    const auto updateTarget = [&](Vec3 point) {
        if ((point - target).length() == 0.0) return;
        target = point;
        trajectory.reset();
        trace.clear();
        status = "Ready to plan";
    };
    while (!WindowShouldClose()) {
        const bool focused = IsWindowFocused();
        if (focused && !hadFocus) keys = CameraKeys{};
        hadFocus = focused;
        const float dt = std::min(GetFrameTime(), 0.05F);
        updateCamera(camera, keys, dt, focused, looking);
        const auto mouse = GetMousePosition();
        const Rectangle planButton{static_cast<float>(GetScreenWidth() - 150), 13, 128, 36};
        const Rectangle focusButton{planButton.x - 119, 13, 107, 36};
        const bool interactive = focused && !looking;
        const bool canPlan = interactive && !pendingPlan.valid() && stopped();
        const bool click = interactive && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        if ((focused && IsKeyPressed(keys.focus)) ||
            (click && CheckCollisionPointRec(mouse, focusButton)))
            camera.focus();

        const Camera3D view{toView(camera.position), toView(camera.position + camera.forward()),
                            toView(DemoCamera3D::up), 43.0F, CAMERA_PERSPECTIVE};
        const Rectangle viewport{0.0F, headerHeight, static_cast<float>(GetScreenWidth()),
                                 static_cast<float>(GetScreenHeight() - headerHeight - footerHeight)};
        std::optional<Vec3> candidate;
        if (canPlan && CheckCollisionPointRec(mouse, viewport) && !CheckCollisionPointRec(mouse, goalPanel)) {
            constexpr double heightStep = 0.05;
            const double height = std::clamp(target.z + GetMouseWheelMove() * heightStep,
                                             0.0, DemoScene3D::maxGoalHeight);
            updateTarget({target.x, target.y, height});
            const auto ray = GetScreenToWorldRay(mouse, view);
            candidate = goalOnPlane(fromView(ray.position), fromView(ray.direction), target.z);
            if (click && candidate) updateTarget(*candidate);
        }

        if (canPlan && click && CheckCollisionPointRec(mouse, planButton)) {
            if (trajectory) {
                elapsed = 0.0;
                trajectory->sample(elapsed, angles);
            } else {
                try {
                    pendingPlan = std::async(std::launch::async,
                        [&scene, start = angles, target, stop = stopPlanning.get_token()] {
                            return scene.planFrom(start, target, stop);
                        });
                    status = "Planning path";
                } catch (const std::exception& error) {
                    status = "Could not start planner";
                    TraceLog(LOG_ERROR, "3D planner could not start: %s", error.what());
                }
            }
        }

        if (pendingPlan.valid() && pendingPlan.wait_for(std::chrono::seconds{0}) == std::future_status::ready) {
            try {
                auto path = pendingPlan.get();
                if (path.found()) {
                    JointTrajectory3D route(std::move(path), scene.limits);
                    auto sample = angles;
                    route.sample(0.0, sample);
                    if (sample != angles)
                        throw std::logic_error("Planned start does not match the current arm pose");
                    constexpr int samples = 160;
                    trace.reserve(samples + 1);
                    for (int i = 0; i <= samples; ++i) {
                        route.sample(route.duration() * (static_cast<double>(i) / samples), sample);
                        trace.push_back(toView(scene.tipAt(sample)));
                    }
                    trajectory.emplace(std::move(route));
                    elapsed = 0.0;
                } else {
                    status = planningMessage(path.failure);
                }
            } catch (const std::exception& error) {
                trace.clear();
                status = "Could not plan this goal";
                TraceLog(LOG_ERROR, "3D demo planning failed: %s", error.what());
            }
        }

        std::optional<double> progress;
        if (trajectory) {
            elapsed = std::min(elapsed + dt, trajectory->duration());
            trajectory->sample(elapsed, angles);
            const bool finished = elapsed >= trajectory->duration();
            status = finished ? "Goal reached" : "Following timed route";
            progress = finished ? 1.0 : elapsed / trajectory->duration();
        }
        const auto frames = forwardKinematics3D(scene.poseAt(angles));

        BeginDrawing();
        ClearBackground(background);
        BeginMode3D(view);
        drawScene(scene, frames, target, candidate, trace);
        EndMode3D();
        const bool available = interactive && !pendingPlan.valid() && stopped();
        drawInterface(planButton, focusButton, trajectory ? "Replay" : "Plan path", status,
                      target, interactive, available, mouse, progress);
        EndDrawing();
    }
    stopPlanning.request_stop();
    if (looking) EnableCursor();
    CloseWindow();
}
