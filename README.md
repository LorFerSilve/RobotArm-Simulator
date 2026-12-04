# RobotArm-Simulator

A modular C++20 robotic arm simulator with custom kinematics, Jacobian-based motion control, an interactive 2D workspace, and a 3D planning demo.

## Current functionality

- Planar forward kinematics for any number of revolute joints.
- Spatial forward and inverse kinematics for serial revolute chains in the C++ core.
- Spatial capsule collision checks and joint-space planning against static spheres and boxes.
- Fixed-timestep joint simulation using joint velocities.
- Analytic 2 x N Jacobian, Cartesian end-effector velocity, and 2-joint determinant.
- Custom damped least-squares inverse kinematics, velocity limiting, and target tolerance.
- Collision-aware GUI motion with analytic two-link IK, configurable elbow passage, motion bounds, and link, obstacle and target checks.
- CLI frame telemetry, planning-scenario replay and 42 automatic tests using CTest.
- Interactive 2D GUI, using raylib **only** for display and input: target selection by mouse, real-time telemetry, pause/reset, grid and zoom.
- Interactive 3D demo with a free-fly camera, a movable position goal and collision-checked route playback.
- **Configurable robot arm (Phase 1):** edit each link's length and radius, initial joint angle, rotation range, maximum speed and maximum acceleration for 2–6 joints in the GUI.

The GUI and CLI use the **same** C++20 robotics engine. The GUI simulates **kinematics only**, without forces, torques, or 3D dynamics. Its motion controller now prevents specified link overlaps but does not model full rigid-body physics.

## Build the CLI and run tests

Requires CMake 3.20+ and a C++20 compiler:

```powershell
cmake -S . -B build
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

On Windows with Visual Studio:

```powershell
.\build\Debug\robot_cli.exe ik 1.5 1.5 300
```

## Build and launch the interactive GUI

The GUI additionally requires Git and internet access **on the first configuration** to fetch [raylib 6.2](https://github.com/raysan5/raylib/releases/tag/6.2). This external library is downloaded into CMake's ignored build directory and does **not** replace the custom math/IK code. A default CLI/test build does not download raylib.

From a PowerShell terminal at the repository root:

```powershell
cmake -S . -B build -DROBOTARM_BUILD_GUI=ON
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
.\build\Debug\robot_gui.exe
```

The 2D GUI uses 60 Hz fixed-step simulation and a 60 FPS rendering target. Rendering and simulation advance separately. Two joints now use closed-form IK **with equivalent full-turn shoulder configurations** and collision-checked joint-space paths; a smooth, acceleration-limited servo follows the chosen route. Three to six joints use a bounded, goal-aware configuration-space path planner instead of repeatedly applying a local DLS velocity command. The path planner uses multi-start constrained IK to find a safe goal configuration, then direct joint interpolation or a bidirectional RRT-Connect search, followed by an acceleration-limited joint-space follower.

### GUI controls

| Input | Function |
| --- | --- |
| Left click/drag within the canvas | Brake the active motion and choose a target. The physical target moves on release, and planning starts from rest |
| `SCENE` → `TARGET OBJECT` | Select a position, pose or approach task and set the tool heading |
| `Space` | Freeze or resume the simulation clock and motion state |
| `X` | Cancel the active goal and bring the arm to a controlled stop |
| `E` | Hold the current pose immediately. Select a target or reset to resume motion |
| `R` | Reset to initial pose and target |
| `2` | Two-joint robot preset |
| `3` | Three-joint robot preset |
| `4` | Four-joint robot preset (2 m per link) |
| `5` | Five-joint robot preset (2 m per link, starting tip near `(4,-9)`) |
| Mouse wheel over canvas | Zoom |
| `CONFIGURE` tab | Edit a draft robot configuration |
| `+ ADD JOINT` / `- REMOVE JOINT` | Change the link count (2–6) |
| `APPLY & RESET ROBOT` | Validate and activate new geometry and joint limits, paused |
| `TELEMETRY` tab | Return to live joint measurements |

The right panel shows target and tip coordinates, Cartesian speed, goal error, simulation time, per-joint angles and angular velocities.

The two-link planner uses the configured elbow range. A geometrically
reachable pose within the position tolerance is accepted if it meets the
joint and collision constraints. The bounded search reports **NO SAFE PATH FOUND**
if it cannot find a route. **EMERGENCY STOP** identifies an execution
step that was rejected or a manual emergency stop.

## Moving obstacle demo in 2D

After building the Windows Release GUI, launch the crossing scenario.

```powershell
.\build\Release\robot_gui.exe --moving-obstacle-demo
```

The circle moves along the marked line at constant speed and then rests at
its destination. **Space** pauses or resumes the simulation. **R** restarts
both the arm and obstacle.

The demo initially plans against the circle's start position. During motion,
it checks each complete robot step against an envelope containing the circle
throughout that tick. A step is accepted only when a fully checked stop and
hold are available from the next pose. The forecast runs the same braking
curve as the follower, with a bound of 360 ticks. If no step or stop can be
certified, the demo holds the arm and freezes the simulation clock.

After braking, the arm waits at rest while the background planner searches
around the obstacle's remaining swept area. It checks the resulting route
against that area before moving again. The `MovingObstacle2D` regression
covers a crossing between tick endpoints and the complete stop and replan.

## Interactive 3D demo

Build with `ROBOTARM_BUILD_GUI=ON` as above. With the Visual Studio Debug build,
launch the 3D window with the following command.

```powershell
.\build\Debug\robot_gui_3d.exe
```

The demo opens with a three-joint arm, a sphere and a goal. The base rotates
about a vertical axis. The shoulder and elbow each rotate about a horizontal
hinge axis and bend in the same vertical plane, which follows the base. The
cylindrical hinge pins show the rotation axes during movement.

The base covers a full turn between its angular limits. The shoulder and
elbow can reach close to the base and low over the floor. For an off-axis
goal, the demo computes the possible base directions and elbow branches,
checks the resulting tool positions, and tries clear direct edges before
searching for a detour. On the base axis, a bounded pose search explores
possible base directions for clearance. The panel reports
`Outside arm workspace`, `Goal pose is blocked` or `Path search exhausted`.

Point at the scene to preview a goal at the selected height. Click to place
it and use the mouse wheel to adjust its height in 5 cm steps. The panel
shows the goal's coordinates in metres. **Plan path** searches in the
background from the arm's current stopped pose, then plays the checked route.

Choosing a new goal during motion completes the active segment up to its
next rest waypoint. The arm then plans automatically to the latest goal from
that exact pose. Edits during planning cancel the current request and
supersede its result. The arm holds the stopped pose if the latest search
fails. **Replay** explicitly rewinds the current completed route to its start.

The arm accelerates and decelerates along the collision-checked joint-space
segments. The base, shoulder and elbow each have a speed and acceleration
limit in `DemoScene3D`. The joints share the same progress through a segment
and reach zero velocity and acceleration at every waypoint. The green
trace shows the sampled end-effector path.

| Input | Function |
| --- | --- |
| Left click in the scene | Set the goal's horizontal position at the displayed height |
| Scroll in the scene | Raise or lower the goal |
| Hold right mouse button and move the mouse | Look around |
| `Z` / `S` | Fly forward / backward along the viewing direction |
| `Q` / `D` | Move left / right |
| `A` or `Space` | Fly up along the world's vertical axis |
| `E` | Fly down along the world's vertical axis |
| `F` or **Focus** | Return to the view of the arm and obstacle |

The camera reads the active keyboard layout when the window opens and when
it regains focus, so the labels match the typed letters on AZERTY.

## Math and IK conventions

- Angles are stored in radians (relative to the previous link), speeds in rad/s; GUI/CLI display degrees and degrees/s.
- The 2D base is fixed at `(0, 0)` metres. Planar forward kinematics returns the base and every link endpoint.
- The end-effector Jacobian has two rows and N columns. For two joints only, its determinant can be evaluated.
- Inverse kinematics uses `qdot = J^T (J J^T + lambda^2 I)^-1 * positionGain * (target - tip)`, followed by a uniform angular velocity limit.
- The timestep is `1/60` simulated second; no dynamics or hardware control is implemented.

## Phase 5 — Spatial forward kinematics

`Vec3` stores positions and directions. A `Transform3D` maps local
coordinates into the parent frame. `parent * local` applies the local
transform first. Points include translation, and directions use rotation.
Positions are in metres, and angles are in radians using the right-hand rule.

Each `Joint3D` defines its axis in the incoming joint frame. The child
world pose is `parent * rotation(axis, angle) * linkAtZero`, where
`linkAtZero` specifies the fixed link offset and rotation.
`forwardKinematics3D()` returns the base pose and each child pose in
world coordinates, ending with the tool pose. Pass a base transform to
position and orient the entire arm. The default base is the identity.

```cpp
#include "robotics/kinematics/ForwardKinematics3D.hpp"

#include <array>
#include <numbers>

using robotics::kinematics::Joint3D;
using robotics::kinematics::forwardKinematics3D;
using robotics::math::Transform3D;

const double quarterTurn = std::numbers::pi / 2.0;
const std::array arm{
    Joint3D{{0.0, 0.0, 1.0}, quarterTurn, Transform3D::fromTranslation({1.0, 0.0, 0.0})},
    Joint3D{{1.0, 0.0, 0.0}, quarterTurn, Transform3D::fromTranslation({0.0, 1.0, 0.0})}
};
const auto frames = forwardKinematics3D(arm);
const auto tip = frames.back().translation(); // Approximately (0, 1, 1) metres.
```

`SpatialMath3D` tests the vector and transform operations. The
`ForwardKinematics3D` regression checks a known spatial chain with
joint and fixed rotations, matching poses for a planar chain, and
rejection of invalid axes, angles and overflowing world positions.

## Phase 5 — Spatial Jacobians and inverse kinematics

`endEffectorJacobian3D()` takes the arm and its forward-kinematics
frames for the same configuration. Each column gives the change in
tool position and orientation per radian of its joint, expressed in world
axes. The linear part is the world joint axis crossed with the vector from
the joint pivot to the tool. The angular part is the world joint axis.

`solvePositionIK3D()` accepts a world-space point.
`solvePoseIK3D()` accepts a world-space transform and checks both
position and orientation tolerances. The orientation error is the
shortest relative rotation in world axes, with its magnitude in radians.
`IKSettings3D::orientationWeight` converts that angular error to metres
for the pose solve.

The solver starts at the supplied joint angles and uses damped least
squares with a maximum angular update and a fixed iteration budget.
`IKResult3D` provides the last accepted angles and remaining errors.
`Reached` means the target met its tolerances. `Stalled` means the local
search found no improving update. `IterationLimit` signals exhaustion
of the configured budget.

The following pose request turns a tool about its own axis while holding
the tool point at `(0, 0, 0.4)` metres.

```cpp
#include "robotics/kinematics/InverseKinematics3D.hpp"

#include <array>
#include <numbers>

using robotics::kinematics::Joint3D;
using robotics::kinematics::solvePoseIK3D;
using robotics::math::Transform3D;

const auto offset = Transform3D::fromTranslation({0.0, 0.0, 0.4});
const std::array wrist{Joint3D{{0.0, 0.0, 1.0}, 0.0, offset}};
const auto target = offset * Transform3D::fromAxisAngle({0.0, 0.0, 1.0}, std::numbers::pi);
const auto result = solvePoseIK3D(wrist, target);
```

`Jacobian3D` checks the analytic columns against finite differences.
`SpatialMath3D` covers small rotations and half-turns.
`InverseKinematics3D` covers spatial position and pose targets,
rank-deficient arms, and explicit outcomes on stalled or bounded solves.

## Phase 5 — Spatial collision detection and planning

`CollisionScene3D` holds static world-space spheres and axis-aligned boxes.
Each link is a capsule between consecutive forward-kinematics frame origins.
Supply one radius per link in base-to-tool order, or leave the list empty
for centrelines. The scene and self clearances add to these radii.
An optional `floorHeight` gives the world Z height of a floor. Moving links
beyond the mounted base must keep their capsule and obstacle clearance above
it throughout each swept edge.
Self-collision checks pairs of nonadjacent links. Links joined through
coincident wrist axes count as neighbours.

`armClear3D()` checks a configuration. `sweptArmClear3D()` checks a
continuous linear interpolation of joint angles. It bounds capsule motion
on each interval and subdivides where clearance needs a tighter bound.
Contact and intervals that exhaust the subdivision budget are rejected.

`planJointPath3D()` accepts joint angles. `planPositionPath3D()` and
`planPosePath3D()` generate candidate configurations with bounded IK.
All three accept inclusive joint limits. An equal minimum and maximum
locks a joint. The planner tries a direct edge, then uses a bounded
RRT-Connect search for a detour. The returned joint-space waypoints use
linear interpolation, with each edge checked by the sweep certificate.
Failure or cancellation returns an empty path and a status.

`JointTrajectory3D` assigns times to those checked edges. A monotonic
quintic profile keeps the poses on each original edge and ends each segment
at rest. Its duration accounts for the tightest speed or acceleration
bound among all moving joints. `sample()` can return angles, angular
velocities and angular accelerations for a specified time.

The following C++ example plans and times a tilt around a sphere.

```cpp
#include "robotics/kinematics/JointTrajectory3D.hpp"
#include "robotics/kinematics/PathPlanning3D.hpp"

#include <array>

using robotics::geometry::Sphere3D;
using robotics::kinematics::CollisionScene3D;
using robotics::kinematics::Joint3D;
using robotics::kinematics::JointLimits3D;
using robotics::kinematics::JointTrajectory3D;
using robotics::kinematics::planJointPath3D;
using robotics::math::Transform3D;

const std::array arm{
    Joint3D{{0.0, 0.0, 1.0}, -0.75},
    Joint3D{{0.0, 1.0, 0.0}, 0.0, Transform3D::fromTranslation({2.0, 0.0, 0.0})}
};
const std::array limits{JointLimits3D{-1.0, 1.0, 0.95, 3.0}, JointLimits3D{0.0, 0.9, 0.75, 2.2}};
const std::array goal{0.75, 0.0};
const CollisionScene3D scene{.obstacles = {Sphere3D{{1.3, 0.0, 0.0}, 0.3}},
                             .linkRadii = {0.05, 0.06}, .obstacleClearance = 0.01};
const auto route = planJointPath3D(arm, limits, goal, scene);
if (route.found()) {
    const JointTrajectory3D trajectory(route, limits);
    std::array<double, 2> angles{};
    trajectory.sample(trajectory.duration() / 2.0, angles);
}
```

`Collision3D` covers grazing contact, box corners, skew self-collision
and narrow contacts between sampled poses. `PathPlanning3D` checks
spatial detours, position and pose targets, joint limits and failure status.
`JointTrajectory3D` tests motion limits, zero speed and acceleration at
waypoints, and synchronized progress along the original edges.

## 2D-D — Tool pose and surface approaches

In **SCENE → TARGET OBJECT**, choose a task and then click the canvas.
Editing the task brakes any active motion and applies the settings to the
next target selection.

| Task | Click position | Completion |
| --- | --- | --- |
| **POSITION** | Desired tip position | Tip reaches the position tolerance |
| **POSE** | Desired tip position | Tip position and tool heading reach their tolerances |
| **APPROACH** | Centre of the target object | Tool reaches the near surface along the chosen heading |

**POSE** and **APPROACH** require at least three joints. The tool frame
origin is the centreline tip, with local +x pointing outward along the
terminal link and +y pointing counterclockwise. Heading is measured from
world +x. The canvas draws both the live and requested tool frames.

An approach first plans to a stand-off point. During transit the entire
tool is subject to the object clearance. The final leg follows a
certified corridor to the circle or axis-aligned rectangle, holding the
requested heading within tolerance. Only the terminal tool section may
contact the target during that leg. An obstructed or uncertifiable
approach is rejected. The GUI defaults are 5 mm position tolerance and
1 degree heading tolerance.

The C++ planner accepts these tasks through `MotionSettings2D::toolTask`.
Its angle is in radians. An approach distance of zero requests a pose.
A positive distance requests a surface approach to the configured solid
target. `ToolTasks2D` covers position-only arrival, wrapped heading,
surface contact with both shapes, and blocked approaches.

## Motion safety in the GUI

`advanceTowardTarget` (in `SmoothMotion2D`) is an independent fixed-step
controller. For two joints it calculates a closed-form target pose, keeps the
initial elbow sign, and applies bounded speed, acceleration and braking.
For 3+ joints it uses the existing Jacobian solver, checks joint clearance
and nonadjacent link separation, and shortens unsafe proposed steps.

Defaults: 2 rad/s maximum angular speed, 6 rad/s² maximum angular
acceleration, 0.14 rad elbow margin, 0.10 m nonadjacent-link clearance.
These are **kinematic simulation constraints**, not a certified industrial
collision model. Reaching every feasible goal is not guaranteed.

## Configurable robot arm — Phase 1

The right-hand **CONFIGURE** tab contains a simple, dependency-free editor
built with raylib controls. Select a joint with the arrow buttons; use +/- to
adjust its **length and link radius (metres), initial angle (degrees), minimum/maximum angle
(degrees), maximum angular speed (degrees/s)**, and **maximum angular
acceleration (degrees/s²)**. Add or remove joints (minimum 2, maximum 6 in
the current GUI). Changes are drafts until **APPLY & RESET ROBOT** is clicked.

Applying a valid configuration resets the arm to its configured initial
angles, resets simulated time, and pauses the simulation. Press **Space** to
resume; press **R** to reset to the *last applied* configuration. The original
`2` and `3` shortcuts still load their respective presets. Configurations
are held in memory for this session, not yet saved to a file.

The geometry and initial limits are represented by
`JointDefinition2D`; `Robot2D` contains the **mutable runtime state**
plus the independent per-joint limits. `makeRobot2D` validates the settings
before activating them. In addition to the existing geometric safeguards,
the motion controller now enforces each joint's configured range, speed,
and acceleration caps (up to the engine's global caps).

### Controlled elbow reconfiguration

Internal joints use their starting elbow branch by default. In **CONFIG**,
select a joint after the shoulder and turn **Straight passage (0 deg)** on.
Set its minimum and maximum angles on opposite sides of zero to allow a
branch change. Select **APPLY & RESET ROBOT**, then **Space** to resume.

A straight-capable joint uses its configured range within the folding
margin. The two-link planner considers both permitted IK solutions. Redundant
arms can also search across zero for the joints where passage is enabled.
Every planned passage uses the existing swept collision checks, joint limits,
and speed, acceleration and jerk bounds. If the straight pose lies in a
blocked corridor, the planner can only offer a route when it finds a clear
way through the configured range. The C++ setting is
`JointLimits2D::allowStraightPassage`.

## Recovery planning for redundant arms (3+ joints)

The GUI separates **finding a goal configuration**, **checking safe paths**,
and **following a path**. The reusable C++20 module
`PathPlanning2D.hpp/.cpp` searches for goal poses using bounded, adaptive
damped-Jacobian refinement. It compares a Cartesian-guided path and direct
joint-space edges with available bidirectional RRT-Connect alternatives.
Physical edges and shortcuts must pass the shared collision checks.

The GUI starts planning on a worker when the user **releases the mouse
button**. Superseded requests can be cancelled. The follower moves all
joints along the selected trajectory with a shared quintic time parameter
and checks each step against the current constraints. The two-joint planner
uses analytic IK on the current elbow branch.

## Playtest safety improvement: target objects and tightly folded arms

The GUI now treats the clicked target as a **physical keep-out area** rather
than a purely mathematical point. It checks a target radius of 0.16 m
against all upstream arm links. The last link is allowed into a short
tool-tip zone of twice that radius so that the end effector can arrive.
This is an intentionally simplified contact model, not a rigid-body
simulation with detailed gripper geometry or object collision shapes.
If the target is already underneath an intermediate link, the planner
now looks for a **safe retreat** that reduces the existing contact before
continuing toward a collision-free final pose. It does not drive any link
deeper into the newly selected target.

The GUI also uses a tighter **fold margin of 0.55 rad** (about 31.5 degrees)
from the fully folded, overlapping pose. Its joint presets and configurator
ranges reflect this restriction. Custom configurations that would fold too
tightly are rejected on Apply. The two-joint controller checks its target
approach before accepting each simulation step; the multi-joint planner
checks the entire planned path, plus its actual per-frame movement.

The reusable engine retains its previous opt-in defaults
(`foldClearance=jointClearance=0.14`, `targetClearance=0`) to avoid
breaking existing CLI scenarios. Configure the new margins using
`MotionSettings2D`. A larger clearance reduces the reachable workspace.
In particular, **NO SAFE PATH FOUND** can mean that a goal is excluded by
the target/arm safety envelopes, or that the bounded search did not find a
valid path. The GUI does not yet guarantee a detour for every feasible goal.

## Target-aware recovery planning (playtest fix)

The configuration-space planner now distinguishes two different operations:

1. **Finding inverse-kinematics solutions** is a mathematical search, not a
   physical trajectory. Constrained IK can explore intermediate joint poses
   that would overlap the target object, but a *final* candidate is only
   accepted if all arm-link and target clearances are satisfied.
2. **Executing the joint-space path** must remain safe. Every interpolated
   path edge and every follower step checks collision. If the target was
   selected beneath an already occupied arm segment, the only permitted
   escape motion is one that never increases that segment's target
   penetration and never creates contact with another segment.

This removes an overly restrictive check that discarded feasible targets
while searching for a goal pose. It also allows the robot to **move away
first, then approach the target from a safe direction**, when the bounded
planner can find such a path. A target overlapping the immovable base
cannot be cleared and is rejected.

The new regression tests cover both a collision-prone straight-line route
and the safe retreat from a target initially under arm segments. As before,
a bounded RRT search can still fail to find some feasible paths, so
`NO SAFE PATH FOUND` never proves that the position is impossible.

## Two-joint detours (playtest regression)

A two-joint arm may reach a Cartesian target safely even when the **shortest
shoulder rotation** would sweep the first link through that target. The
two-joint planner now enumerates equivalent analytical IK poses whose
shoulder angles differ by whole turns (`2*pi`) within the configured ranges.
It checks direct joint-space
transitions first, then tries the existing RRT-Connect fallback if necessary.

For example, from an arm with 4 m and 2 m links at end-effector position
`(4, 0)`, the target `(2, 3)` lies in the swept area of the short shoulder
rotation. With a shoulder range of `[-2*pi, 2*pi]`, moving around in the
opposite direction can instead reach the target safely. This case is
verified in `test_two_joint_detour.cpp`, including the executed motion,
target clearance, speed and acceleration limits.

A route involving an extra revolution must fit the configured shoulder
rotation range and pass the target collision checks. Target planning runs
when the mouse button is released.

## Five-joint waypoint follower and test presets

**Playtest issue:** a planned route was geometrically valid but the robot
sometimes stopped near a target when its separate per-joint speed controllers
made the executed movement deviate from the checked straight-line segment
in joint space. The `PlannedMotion2D` follower now uses a shared **quintic
smoothstep** progress parameter for all joints along each approved segment.
The segment's duration is chosen to respect the strictest joint speed and
acceleration limit; each segment starts and finishes at rest. This removes
the independent joint-space corner cutting that caused unexpected contact
and blocked states. The planner and target/arm collision checks remain active.

The GUI also supports preset hotkeys **2**, **3**, **4**, and **5**.
Presets 4 and 5 have 2 m links and alternating safe elbow branches.
Preset 5 starts with its end effector near `(4,-9)`; try selecting target
`(-3,-4)` to reproduce the reported five-joint playtest.
The initial target for presets 4/5 is set to the current tip, so the arm
starts at rest until you click a new target. Press **R** to reset the
currently selected configuration.

The `FiveJointRecovery2D` CTest regression checks the planned path,
the actual time-stepped follower, target/link separation, self-collisions,
joint ranges, speed limits and acceleration limits.

**Known limitation:** planned paths stop at intermediate waypoints, rather
than using continuous corner-blending. New goals chosen while a robot is
still moving are not yet handled by a full velocity-continuous replanner.
See `docs/ROADMAP.md`.

## Permanent movement regression suite

The table in [docs/MOTION_SCENARIOS.md](docs/MOTION_SCENARIOS.md) collects
reproducible **(start position, destination position)** transitions,
together with joint poses, robot geometry and constraints. The automated
`MotionScenarioMatrix` test runs the actual controller frame by frame, not
merely the IK solver. The table includes the reported multi-joint
`(~4,-9) -> (-3,-4)` scenario and additional pairs such as
`(1,0) -> (0,1)` and `(2,3) -> (5,4)`.

Each known-reachable case must arrive without self-collisions, target
penetration, joint-limit violations or excess joint acceleration/speed.
Exploratory cases may report that the bounded planner did not find a route,
but may never execute an unsafe route. New playtest failures should be
added as explicit fixtures before being considered fixed.

Target protection no longer exempts the entire final link near the goal.
Only a short end-effector tool zone may approach the target object; the
remaining last-link shaft is tested for contact. Joint-space edges also
use more detailed target checks when their possible Cartesian displacement
could skip over the small target safety zone.

The [GitHub Actions CI workflow](.github/workflows/ci.yml) is configured
to build and run the suite on every push and pull request on Linux and
Windows (the latter also compiles the raylib GUI). Local visual playtesting
is still needed for GUI behavior and complex trajectories.

## Release acceptance tests (2–7 joints)

The new `ReleaseMotionMatrix` (120 motions) and
`ReleaseMotionStress` (600 motions) run on the **actual path planner and
frame-by-frame follower**. Every case contains the positions of the base
and all joints at the start plus the required target. Link lengths and
relative angles are recovered from these positions, so arrival is judged
**only by end-effector position**, never by a predetermined final posture.
All cases are deterministic and independently verified reachable before
being accepted into the mandatory set. All unsafe motion or failure to
reach a required target fails the test.

See [the six-group scenario specification](docs/MOTION_SCENARIOS.md).
Seven joints are covered by the engine tests even though the current GUI
editor stops at six.

## Scene obstacles — Phase 2

The simulator now has an **OBSTACLES** sidebar tab. Obstacles are stored
in world metres as either circles or axis-aligned rectangles, independently
of raylib, via `include/robotics/geometry/Obstacles2D.hpp`.

Controls:

| Shortcut / control | Action |
| --- | --- |
| **OBSTACLES** tab | Open the obstacle editor |
| **C** | Place a circle (left-click canvas; default radius 0.4 m) |
| **B** | Place a rectangle (left-click; default width 1.2 m, height 0.7 m) |
| **V** | Select or drag an existing obstacle with the left mouse button |
| **T** | Return to target-selection mode |
| **Delete** | Remove the selected obstacle |
| **+ / -** in obstacle editor | Adjust the selected radius, width or height |

Up to 16 obstacles can be edited in a scene. A new obstacle, or a moved or
resized obstacle, cannot intersect the robot's *current* pose. Scene editing
pauses the simulator and invalidates the old plan: press **Space** to resume.
A target inside an obstacle is rejected as `NO SAFE PATH FOUND`.

The planner uses the existing bounded IK + RRT-Connect implementation to
look for a collision-free route around obstacles; it can still fail to
find a valid path within its budget. Obstacle checks cover **every link**,
including the tool segment. The default 0.10 m scene margin is measured
from each link's surface. A link's configured radius is added to that
margin in centreline queries.
The collision functions support circular and rectangular solids, with
Euclidean clearances (not only axis-aligned bounding boxes).

Changing scene geometry invalidates the old path and invokes an emergency
stop. The follower certifies linear steps and bounded spline arcs against
the current static scene.

The new `Obstacles2D` CTest checks geometry, clearances, impossible targets,
invalid starting configurations, the planner and the actual follower.
It also verifies a known reachable **long-way obstacle detour** where the
shorter shoulder rotation crosses a circle.
The existing 120-case and 600-case motion matrix tests still run in CI.

## Phase 3 — Non-blocking, cancelable planning and error reasons

Robot path planning uses a C++20 `std::jthread` worker through
`AsyncPlanner2D`. The GUI stays responsive while multi-start IK and RRT
run. A new mouse target, obstacle edit, robot preset or reset cancels the
previous search; outdated results are never installed.

The planner reports differentiated statuses: `OUT OF REACH`, `TARGET
BLOCKED`, `NO VALID IK SOLUTION`, `PATH SEARCH BUDGET EXHAUSTED`, and
`PLANNING CANCELLED`. Failed searches still stop safely rather than
moving the robot through the target or another arm link.

Existing synchronous planner functions remain available for CLI, tests,
and other code. Async and diagnostics regressions are included in CTest.
A finite RRT sampling budget still makes the planner *incomplete*; a
search-budget failure is not a proof of impossibility.

## Phase 3 — Coordinated C2 trajectory smoothing

The planner now generates a collision-checked quintic Hermite trajectory
from its joint-space waypoints, before returning a path. At compatible
corners it uses shared joint-space tangents and zero second derivatives,
so angles, angular velocity and angular acceleration are continuous
(`C2`) **through the corner**. All joints follow the same global clock.
The global duration is sized from per-joint speed, acceleration, and a
global jerk bound (default 120 rad/s³) with conservative numerical margins.

An interval's quintic Bézier controls bound its joint angles and the
maximum displacement of each link from the midpoint. That bound certifies
the **entire arc** against static scene obstacles, self-contact and target
shaft contact. Planning and execution subdivide intervals when the margins
are inconclusive. The planner tries up to three tangent reductions at a
corner before using a rest-to-rest segment. Such a segment follows its
original joint-space line and can use the linear explicit-target retreat
check. The legacy radius-only retreat still uses its sampled check.

A goal change or **X** slows the active trajectory's clock smoothly,
preserving the current position, velocity and acceleration at the switch.
Braking follows the same path and revalidates clearance at every step.
The planner uses the stopped pose for the latest committed goal. **E**
or a rejected execution step holds the pose immediately and cancels
automatic continuation. **Space** freezes the simulation clock, including
any brake in progress.

The GUI prepares this trajectory on the asynchronous worker, so smoothing
itself does not interrupt rendering. `SmoothTrajectory2D` verifies
coordinated arrival and motion limits. `MotionTransitions2D` verifies
retargeting with nonzero acceleration, both stop modes and an intermediate
collision on a curved arc whose endpoint chord is clear.

## Phase 3 — Obstacle-aware IK goal search

A previous numerical-search limitation treated virtual IK iterations as if
they were physical robot movements, rejecting intermediate guesses that
would intersect scene obstacles. The goal search now restricts these
*virtual* samples by joint ranges and elbow branches but permits transient
scene contact during calculation. **Only a collision-free final IK pose**
is accepted, and the real RRT path and follower remain fully checked
against all obstacle and target clearances.

For redundant arms, the planner tries Cartesian guidance first. When more
search is warranted, it refines the starting pose, then alternates full-range
seeds with local restarts around the pose with the smallest position error
or the first clear IK goal. The local neighborhood expands when progress
stalls. The planner uses at most 72 IK seeds and tries direct edges to the
distinct clear goals. Goals needing a detour share a growth budget, taking
short RRT-Connect turns and keeping their trees between turns. Each search
can use up to 1,800 growth iterations, with up to 28,800 across the request.
The planner compares at most three prepared routes and can stop early near
the straight-line distance.

IK, RRT and spline joint coordinates use the intersection of the configured
limits and the permitted interval for that joint. The spline's control
points keep each joint coordinate inside that interval between samples.

After the first RRT search turn without a route, the planner can spend part
of the same growth budget sampling one joint at an active limit. This helps
find narrow passages close to a limit. The other coordinates and regular
full-range samples keep exploring the rest of the joint space. All edges
go through the existing collision checks.

The GUI distinguishes `IK SEARCH BUDGET EXHAUSTED` (no pose within
tolerance found), `IK FOUND ONLY COLLIDING POSES` (reached poses failed
the collision checks), and `PATH SEARCH BUDGET EXHAUSTED` (a clear pose
was found without a certified route). The two budget results describe the
bounded search outcome. `RobustPlanning2D` tests recovered detours, a narrow
passage beside a joint limit, rejection when the passage closes, disconnected
branches and the three failure outcomes.

## Live end-effector path silhouette

After a successful path search, the canvas draws a subtle **light-blue
preview line** showing where the **end effector** will travel on its way
to the clicked target. The line follows the actual planned trajectory:
the pre-validated quintic spline when available, or the verified
joint-space polyline when spline smoothing was not safe. Each intermediate
joint pose is projected into 2D with forward kinematics, so the preview
also depicts long-way shoulder rotations and detours around obstacles.

The trace is sampled during background planning and transferred along with
the plan. Rendering only draws these cached world-space points, without
rerunning IK or planning on the GUI thread. A preview is visible while
a valid motion is underway, including when it is paused. It disappears
once the target is reached, when the user begins choosing another target,
or whenever the scene/robot changes or planning fails.

The `TrajectoryPreview2D` CTest verifies that the trace starts at
the current tool position, ends at the planned target, depicts a nontrivial
two-joint detour, follows the executed end-effector motion, and clears on
reset or an unsuccessful plan. Existing release-matrix, obstacle and
asynchronous-planning tests remain enabled.

## Cartesian-efficient tip paths and honest unreachable diagnostics

The planner first attempts to **lift a nearly straight Cartesian
end-effector route to joint space** by solving a sequence of intermediate
IK targets. Every intermediate robot state and every connecting
joint-space motion is subjected to the same joint-limit, self-collision,
target-contact, and scene-obstacle checks as before. If the lift fails,
the existing collision-checked IK/RRT planner is used as fallback.
For two-joint arms it compares valid straight-guided and direct paths
using **the actual sampled distance travelled by the end effector**,
rather than choosing whichever configuration changes the joints least.
This is an optimization heuristic, not a global shortest-path proof.

The telemetry panel shows the planned tip travel in metres alongside the
Euclidean direct distance (a lower bound). The preview line remains
derived from the exact motion geometry used by the follower.

A two-joint target can be reachable in forward/inverse kinematics yet
inaccessible by a safe continuous motion with the currently configured
joint ranges. The planner now diagnoses an important instance:
`TARGET BLOCKS SHOULDER ROTATION`. If the target lies inside the first
link's turning radius, every permitted shoulder winding may sweep that
link through the target safety zone. The screenshot regression with
two 1 m links, initial shoulder -164.85°, elbow -93.18°, and target
`(-0.36,-0.80)` is such an example. The negative-elbow IK solution
at shoulder -50.24° is geometrically valid but the short shoulder route
would strike the target. An opposite-direction solution at roughly
-410.24° exceeds the configured -360° shoulder limit. These limits
are **never** expanded silently; change them only if the actual robot
hardware is designed to permit further rotation. A bounded RRT failure
for other scenes still does not prove that a route is impossible.

The `CartesianTipOptimization` regression compares tip travel against
the original direct joint interpolation, verifies a near-straight
collision-free motion, and checks correct diagnostics for the reported
shoulder-barrier scenario and an unreachable inner workspace.

## Objective-aware Cartesian path shortening around obstacles

When a nearly straight Cartesian IK lift is blocked, the bounded RRT
fallback no longer uses the **farthest possible joint-space shortcut**
as its only simplification. It now evaluates shortcuts by the actual
distance travelled by the end effector during the proposed
joint-space interpolation, sampled through forward kinematics.

A shortcut is accepted **only** if it reduces the Cartesian tool-travel
objective by at least 2 mm and the existing full edge checker validates
joint ranges, branch/folding limits, target-object clearance, self-contact
and all scene obstacles. A bounded number of deterministic passes and
collision checks keeps the optimizer responsive in the background worker.
It retains the original validated path if no cost-improving shortcut exists.

The initial search compares independently found paths when the available
route merits further search. It considers up to four RRT alternatives for
two joints or three successfully prepared routes for redundant arms.

### Cost-aware RRT search

In an obstacle scene, a feasible route gives the planner a distance to
improve. It can spend up to 480 unspent RRT growth iterations comparing up
to four additional routes. The sampler favors poses whose tool tip lies
within an ellipse with the start and requested goal as foci. The current
best route length plus the goal-position tolerance bounds that ellipse.
[Informed sampling distance heuristic](https://arxiv.org/abs/1706.06454)

Every third sampling turn uses a full-range draw. On other turns the sampler
tries up to four draws. If none fit inside the ellipse, it uses the first
draw. The planner checks every edge and selects the lowest sampled tool
travel distance among the validated routes found within the budget, measured
after spline smoothing or its certified fallback.
All movement safety checks and the previous 600-motion release stress
suite remain active. The `ObstacleTipOptimization` regression includes
a circle that blocks a short shoulder turn, compares the selected route
against a known-safe full-turn route, checks a redundant-arm obstacle
scenario, and executes both trajectories frame by frame.

## Core engine audit (memory, performance, SOLID / GRASP)

A focused audit is documented in
[docs/ENGINE_AUDIT.md](docs/ENGINE_AUDIT.md). It reviews the actual
C++20 implementation, its existing architectural boundaries and the
highest-frequency allocation/recomputation sites.

The main changes are a reusable forward-kinematics buffer for evaluating
candidate joint angles, a shared collision-geometry check without duplicate
FK work, allocation-free target-clearance predicates, reusable target-depth
buffers during swept-edge checking, and no repeated obstacle-shape validation
inside link-by-link batch queries. Original public APIs are preserved.

All safety predicates, cancellation and trajectory-sampling constraints
remain active, with new cross-check tests against the original geometry
APIs. **No percentage speedup is claimed without a controlled benchmark.**
The audit includes the next measurements and architecture refactors that
would be justified by actual usage.

## Phase 4 — Diagnostics, visual analysis and replay

The **ANALYZE** tab shows a rolling graph of up to 3,600 simulation
samples (approximately 60 seconds at 60 Hz). The six graph choices are:
joint angle, angular velocity, angular acceleration, Cartesian
end-effector error, Jacobian spectral condition number, and planner
state. Select a joint with the previous/next arrows. Angular values
are displayed in degrees (per second, per second squared). The
condition number works for a **2 x N** Jacobian, not just two joints;
infinite values correctly indicate a rank-deficient/singular pose.

In the canvas, the ANALYZE tab also draws faint paths for intermediate
joints, a preview of the planned final robot configuration, and a
translucent indication of the robot/link and target collision margins.
These are visualization aids and **not certified swept-volume safety**.

### Recording and playback

The engine stores time, all link lengths and radii, joint angles/velocities,
Cartesian target, explicit target geometry and tool-contact length,
scene obstacles and planner state for each sample.
Error, accelerations and Jacobian condition are derived from the recorded
geometry. The diagnostic record has a bounded capacity of 3,600 frames
in order to avoid unbounded GUI memory usage.

Use **SAVE SESSION** to export the current rolling history to
`robotarm-session.rarm` in the program's working directory. Use
**LOAD SESSION** to load a previously saved recording, then **REPLAY**,
**PLAY / PAUSE** and **NEXT** to inspect individual recorded states.
Press **EXIT** to leave replay mode; returning to the live simulator
remains paused and requires **Space** to plan and resume. Replay never
executes IK/RRT or changes live robot geometry.

The `.rarm` file is a versioned, dependency-free text format. Version 6
preserves tool tasks with their original body centres, target geometry,
link radii and stop states. The reader also accepts versions 2 through 5
as position-goal recordings. Versions 2 and 3 use centreline links.
A malformed file leaves the previous session intact. Git ignores the
GUI's session file.

Phase 4 is covered by `Telemetry2D` CTest, including singularity
detection, derived acceleration, bounded history, file round-trips,
obstacle preservation and malformed-file rejection. The existing
`TrajectoryPreview2D` test additionally checks intermediate joint
traces and predicted final joint angles. The full release motion suite
remains part of CI.

## 2D-E — Reproduce a planning request

Select **ANALYZE → SAVE SCENARIO** to export the most recent request sent
to the planner, including requests that did not find a path. The capture
starts at the pose submitted to the planner, after any required braking.
It includes joint state and limits, motion settings, target geometry,
the tool task and the obstacle layout. Each export replaces
`robotarm-scenario.rarmplan` in the program's working directory.

Load that file with the CLI to compute a new plan using the same planner:

```powershell
.\build\Release\robot_cli.exe plan robotarm-scenario.rarmplan
```

The CLI reports the waypoint count, final error and trajectory duration or
the reason planning failed. Exit code 0 means a path was found, 1 means no path
was found, and 2 indicates invalid arguments, an unreadable file or invalid
planning inputs.
The versioned text file preserves full precision for replanning with the
same build. Version 1 stores branch-locked joints. Version 2 records which
joints allow straight passage. Use **SAVE SESSION** for frame-by-frame playback.

The `PlanningSafetyProperties2D` regression exercises a saved tool
approach through an open or pinched passage, including controlled
retargeting while the tool is in motion. [Motion regression scenarios](docs/MOTION_SCENARIOS.md#planning-and-execution-safety-properties)

## New 2D roadmap — 2D-A, Geometry & Collision Safety (first milestone)

`sweptArmClear2D()` conservatively validates the full linear joint-space
interpolation against static circle and rectangle obstacles, nonadjacent
links and explicit targets. The planner and follower use this certificate
for linear motion, including rest-to-rest spline segments.

Unlike a fixed number of discrete collision samples, this check derives
a bound on the maximum displacement of any link endpoint during a time
interval. If its midpoint has enough clearance to cover that bound,
the **entire** interval is safe for the represented capsule geometry.
Otherwise it subdivides the interval. Collision, cancellation and
exhaustion of the depth or work budget reject the edge. The certificate
assumes static geometry and the numeric accuracy of the 2D model.

The `SweptCollision2D` regression covers a very narrow circle contact
*between* the older 0.04-radian samples, a four-link self-intersection
whose endpoints are both safe, unobstructed movements, cancellation,
and input validation. Existing motion and scene regression suites remain
active.

The `CollisionBoundaries2D` regression tests grazing circles and rectangles
between clear endpoint poses, near misses, and contact with the protected
shaft or nonadjacent links. It also runs the planner and follower through a
passage with 2 mm of spare width after clearance, and checks that they reject
a route with intermediate contact. A positive gap below the numerical guard
can still be rejected if the sweep cannot certify it.

## 2D-A — Explicit target objects and tool-contact geometry

The simulator can now model the selected target as a **solid circle or
axis-aligned rectangle**, not merely a point with an implicit keep-out
radius. In the **SCENE** tab, select **TARGET OBJECT** to edit its shape,
circle radius or rectangle half-dimensions, additional shaft clearance,
and terminal tool-contact length. The target body is drawn in red and
the physical contact section on the final link in green.

For explicit models, the core checks **every upstream link and the
non-tool portion of the final link** against the target object's actual
geometry and configured clearance. Only the specified terminal tool
section may touch the target. A link already in contact may retreat
when the interval check can certify nondecreasing signed distance.
Once a shaft clears the target, it must stay clear. A target touching the
immovable base is rejected.

The target shape and tool length are carried by `MotionSettings2D`
through the asynchronous planner, IK goal validation, RRT edge checking,
spline preparation and execution checks. SCENE edits invalidate the old
plan. Existing `targetClearance`-based functions remain available so
older CLI clients and regression fixtures retain their old behavior;
the GUI opts into the new explicit model.

The continuous target checks apply to the explicit model. Legacy
`targetClearance` retains its sampled behavior. Approach-facing direction
and continuous swept checks for arbitrary curves remain open.

`TargetObject2D` covers both shapes through planning and execution,
including safe retreat, deeper contact, re-entry and a grazing collision
between clear samples.

## 2D-A — Per-link radii and clearance

In **CONFIG**, choose a joint, set **Link radius (m)** and select
**APPLY & RESET ROBOT**. A radius of zero preserves the centreline model
for older configurations. A positive radius gives the link a capsule
with round end caps. Set `JointDefinition2D::linkRadius` when building a
robot through the core API.

| Check | Clearance measured from the centreline |
| --- | --- |
| Static scene obstacle | Link radius + scene margin |
| Nonadjacent links | Both link radii + self-collision margin |
| Explicit target | Protected shaft radius + target clearance |

Adjacent links share a pivot and remain governed by angular limits.
The final shaft is clipped at the tool start and retains its round cap.
The distal tool can contact the selected target. The full last link
is checked against scene obstacles.

The canvas draws each link at its physical width. **ANALYZE** uses the
same scene and shaft margins as the engine, and splits the self-collision
margin evenly across the two participating link envelopes. `LinkRadii2D`
tests asymmetric widths, tangency, swept contact and follower rejection
when a wider tool invalidates an earlier plan.
