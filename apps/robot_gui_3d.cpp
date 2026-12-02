#include "DemoCamera3D.hpp"
#include "DemoScene3D.hpp"

#include <raylib.h>

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <exception>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace {

using robotarm::demo::DemoCamera3D;
using robotarm::demo::DemoScene3D;
using robotarm::demo::RoutePreview3D;
using robotarm::demo::cameraClimbInput;
using robotics::geometry::Sphere3D;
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

// Keep the core's right-handed coordinates and map its vertical axis to raylib Y.
Vector3 toView(Vec3 point) {
    return {static_cast<float>(point.x), static_cast<float>(point.z), -static_cast<float>(point.y)};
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
    DrawPlane({0.0F, -0.02F, 0.0F}, {12.0F, 12.0F}, floorColor);
    for (int i = -12; i <= 12; ++i) {
        const float at = i * 0.5F;
        const Color color = i % 2 == 0 ? gridColor : Color{27, 40, 55, 255};
        DrawLine3D({at, 0.0F, -6.0F}, {at, 0.0F, 6.0F}, color);
        DrawLine3D({-6.0F, 0.0F, at}, {6.0F, 0.0F, at}, color);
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
               Vector3 goal, std::span<const Vector3> trace) {
    drawGround();
    const auto& sphere = std::get<Sphere3D>(scene.collision.obstacles.front());
    const auto center = toView(sphere.center);
    const auto radius = static_cast<float>(sphere.radius);
    DrawSphereEx(center, radius, 24, 32, obstacleColor);
    DrawSphereWires(center, radius + 0.002F, 10, 14, obstacleLines);

    for (std::size_t i = 1; i < trace.size(); ++i)
        DrawLine3D(trace[i - 1], trace[i], routeColor);
    DrawLine3D({goal.x, 0.0F, goal.z}, goal, {72, 131, 118, 255});
    DrawSphereWires(goal, 0.12F, 8, 12, accent);
    DrawSphere(goal, 0.035F, accent);

    drawArm(scene, frames);
}

void button(Rectangle rect, const char* label, bool primary, bool hovered) {
    Color fill = primary ? accent : border;
    if (hovered) fill = primary ? Color{142, 236, 212, 255} : Color{63, 84, 104, 255};
    DrawRectangleRounded(rect, 0.22F, 6, fill);
    DrawText(label, static_cast<int>(rect.x + (rect.width - MeasureText(label, 17)) * 0.5F),
             static_cast<int>(rect.y + (rect.height - 17.0F) * 0.5F), 17,
             primary ? background : textColor);
}

void drawInterface(Rectangle plan, Rectangle focus, const char* action, const char* status,
                   bool interactive, Vector2 mouse, std::optional<double> progress) {
    const int width = GetScreenWidth();
    const int height = GetScreenHeight();
    DrawRectangle(0, 0, width, headerHeight, panel);
    DrawLine(0, headerHeight - 1, width, headerHeight - 1, border);
    DrawText("RobotArm Simulator", 23, 18, 26, textColor);
    DrawText("3D", 292, 23, 18, accent);
    button(plan, action, true, interactive && CheckCollisionPointRec(mouse, plan));
    button(focus, "Focus  F", false, interactive && CheckCollisionPointRec(mouse, focus));

    DrawRectangleRounded({22, 82, 235, 133}, 0.12F, 8, Fade(panel, 0.95F));
    DrawText("Sphere detour", 37, 97, 20, textColor);
    DrawText(status, 37, 125, 16, secondary);
    DrawCircle(42, 159, 4, obstacleLines);
    DrawText("Obstacle", 53, 152, 15, secondary);
    DrawCircle(139, 159, 4, accent);
    DrawText("Goal", 150, 152, 15, secondary);
    if (progress) {
        DrawRectangleRounded({37, 184, 203, 5}, 0.8F, 4, border);
        DrawRectangleRounded({37, 184, static_cast<float>(203 * *progress), 5}, 0.8F, 4, accent);
    }

    DrawRectangle(0, height - footerHeight, width, footerHeight, panel);
    DrawLine(0, height - footerHeight, width, height - footerHeight, border);
    int x = 23;
    for (const char* label : {"Right mouse  Look", "Z/S  Forward/back", "Q/D  Strafe", "A/Space  Up", "E  Down"}) {
        DrawText(label, x, height - 27, 16, secondary);
        x += MeasureText(label, 16) + 32;
    }
}

} // namespace

int main() {
    const DemoScene3D scene;
    const auto goal = toView(forwardKinematics3D(scene.poseAt(scene.goal)).back().translation());
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(1100, 700, "RobotArm Simulator - 3D");
    SetWindowMinSize(800, 520);
    SetTargetFPS(60);

    DemoCamera3D camera;
    camera.focus();
    CameraKeys keys;
    bool hadFocus = IsWindowFocused();
    bool looking = false;
    std::optional<RoutePreview3D> preview;
    std::vector<Vector3> trace;
    double elapsed = 0.0;
    const char* status = "Ready to plan";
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
        const bool click = interactive && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        if ((focused && IsKeyPressed(keys.focus)) ||
            (click && CheckCollisionPointRec(mouse, focusButton)))
            camera.focus();

        if (click && CheckCollisionPointRec(mouse, planButton)) {
            if (!preview) {
                try {
                    const auto path = scene.plan();
                    if (path.found()) {
                        preview.emplace(path);
                        constexpr int samples = 160;
                        trace.reserve(samples + 1);
                        for (int i = 0; i <= samples; ++i) {
                            const auto angles = preview->anglesAt(preview->duration() * i / samples);
                            trace.push_back(toView(forwardKinematics3D(scene.poseAt(angles)).back().translation()));
                        }
                    } else {
                        status = "No clear path found";
                    }
                } catch (const std::exception& error) {
                    preview.reset();
                    trace.clear();
                    status = "Could not plan this scene";
                    TraceLog(LOG_ERROR, "3D demo planning failed: %s", error.what());
                }
            }
            elapsed = 0.0;
        }

        auto pose = scene.start;
        std::optional<double> progress;
        if (preview) {
            elapsed = std::min(elapsed + dt, preview->duration());
            pose = scene.poseAt(preview->anglesAt(elapsed));
            const bool finished = elapsed >= preview->duration();
            status = finished ? "Goal reached" : "Playing verified route";
            progress = finished ? 1.0 : elapsed / preview->duration();
        }
        const auto frames = forwardKinematics3D(pose);

        BeginDrawing();
        ClearBackground(background);
        BeginMode3D({toView(camera.position), toView(camera.position + camera.forward()),
                     toView(DemoCamera3D::up), 43.0F, CAMERA_PERSPECTIVE});
        drawScene(scene, frames, goal, trace);
        EndMode3D();
        drawInterface(planButton, focusButton, preview ? "Replay" : "Plan path",
                      status, interactive, mouse, progress);
        EndDrawing();
    }
    if (looking) EnableCursor();
    CloseWindow();
}
