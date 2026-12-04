# Future features

Features that have been thought through but are not being built. Nothing
here is scheduled, and none has a requirement yet: before one is built it
gets a `REQ-<ID>` in [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md) (RULES.md
15) and leaves this file in the same change. Open work on what already
exists (defects, unmeasured behaviour, follow-ups) is in [TODO.md](TODO.md),
not here.

Entry form: `## ID — the feature, in one line`, then what it gives a team,
what exists today, the approach and what it was chosen over, the first step,
and what is undecided.

## VISION-SIM-1 — AprilTag cameras that see the MuJoCo world's occlusion and tilt

**What it gives.** Under the MuJoCo gateway
([talOS/simulation/mujoco](talOS/simulation/mujoco/README.md)), a simulated
camera stops seeing a tag that a HUB, a TOWER, another robot or a pile of
FUEL hides, and its view tilts when the robot pitches over a BUMP. Pose
estimation is then tested against the dropouts and the tilted views a real
match produces.

**What exists today.** A simulated camera
(`talOS/vision/field_sim/sim_camera.h`, `tag_rasterizer.h`) draws the
field's tags from the robot's true pose on `/sim/state` and runs the real
detector on the image. The MuJoCo gateway publishes `/sim/state` from the
MuJoCo chassis, so a camera node follows the MuJoCo robot without any
change. Two limits, both stated in `sim_camera.h`:

- nothing occludes a tag: the renderer knows the tag layout, not the field;
- the pose is flat: `/sim/state` is x, y and yaw, and the camera is placed
  with `T_field_robot = Trans(x, y, 0) * Rz(yaw)`.

No camera node has been run against the MuJoCo gateway yet.

**Approach.** Keep the tag renderer and give it more truth from MuJoCo:

- the gateway publishes each configured camera's full pose in the field
  frame (position and orientation of the mount on the MuJoCo chassis), on a
  topic the simulated camera reads when it is present;
- for each tag, the gateway casts rays from the camera to the tag's corners
  and centre with MuJoCo's ray query (`mj_ray`) and publishes which tags are
  blocked; the camera leaves a blocked tag out of its image.

Ray casts run on the CPU and give the same answer on every machine, so a
session stays reproducible.

**Chosen over: rendering the images in MuJoCo.** MuJoCo's offscreen
renderer, with tags as textured surfaces, would give occlusion and tilt
directly. It needs an OpenGL context inside the gateway on Linux, macOS and
CI, and the build links no OpenGL/GLFW context; rendered pixels differ
between GPUs, so vision would no longer be reproducible; and four camera
images per frame are heavy to draw and to carry from the gateway to the
camera nodes.

**First step.** Before any of the above: a test that runs a camera node
against the MuJoCo gateway as it is, and checks its pose estimate against
`/sim/state`. That proves the path that should already work.

**Undecided.**

- Whether partial occlusion (some corners blocked) drops the tag or draws
  it clipped. The renderer today reports a tag only when all four corners
  are in the image.
- Whether the camera pose and the blocked-tag list are one topic per camera
  or one for all, and their rate against the camera's frame rate.
- Whether the analytic simulator (`sim_gateway --physics`) should publish
  the same topics with a flat pose and nothing blocked, so camera nodes read
  one interface under both.

## DS-AUTO-1 — Show the selected autonomous routine on the Driver Station

**What it gives.** Drive teams checking the Driver Station dashboard see the
selected autonomous routine name even without opening Studio or `/drive`.

**What exists today.** The RoboRIO publishes `companion/*` link diagnostics
to SmartDashboard ([PRE_MATCH.md](docs/PRE_MATCH.md)), while the chosen
routine (`/autonomous/state` `routine_index`) appears by name on the driver
dashboard (`/drive`) and in Studio; no channel carries it back to the
RoboRIO.

**Approach.** Either carry the routine index or name on a main-processor-to-
RoboRIO wire frame or `Command` field ([DATA_FLOW.md](docs/DATA_FLOW.md),
RULES.md 9), or run a NetworkTables client on the main processor, then
publish the name on the dashboard and update `docs/PRE_MATCH.md`.

**Chosen over.** Keeping the Driver Station unaware and relying solely on
`/drive` when the drive team already runs the browser dashboard.

**First step.** Choose between the hardware wire addition and a main-
processor NetworkTables client.

**Undecided.** Wire protocol bump versus NetworkTables dependency on the
main processor.

## MUJOCO-GEN-1 — Generated robots crossing the 2026 BUMP at low speed

**What it gives.** Generated swerve robots climb the 2026 BUMP cleanly at
low speed (e.g., 4 V) rather than needing run-up momentum.

**What exists today.** `talOS/simulation/mujoco/robots/generate_robot.py`
refuses `bumpers.bottom_m` at or above the FUEL radius (0.07506 m, so a
bumper cannot ride over a piece), while slow crossing of the 2026 BUMP needs
about 0.078 m clearance under every geom for the swerve example's wheelbase
and wheel radius; the example stops at the lip at 4 V and crosses at 12 V
from ~0.2 m run-up, pitching up to ~50 degrees
([robots README](talOS/simulation/mujoco/robots/README.md)).

**Approach.** Support student-describable geometry (chamfered/tapered bumper
profiles, larger wheels, or wheelbase options) without relaxing the bumper
clearance rule.

**Chosen over.** Relaxing `bumpers.bottom_m` above the FUEL radius, which
breaks piece interaction.

**First step.** Prototype the geometry parameter in `generate_robot.py` with
a `rebuilt_2026` 4 V BUMP-crossing component test.

**Undecided.** Which geometry parameters students should specify.

## MUJOCO-GEN-2 — Single-roller intake-and-feed path in the robot generator

**What it gives.** Generated models can describe a robot whose intake roller
runs forward to collect FUEL and backward to feed the shooter, matching
single-roller mechanisms like the 2026 robot.

**What exists today.** `talOS/simulation/mujoco/robots/generate_robot.py`
builds only one feed topology: a separate intake roller plus a dedicated
gate roller under a rear-facing shooter. Belting the gate to the intake at
ratio -1 pushes pieces out of the hopper while collecting.

**Approach.** Add parameter-file support for a shared collect/feed roller
and configurable shooter direction in `generate_robot.py`.

**Chosen over.** Hand-authoring MJCF XML for every single-roller robot.

**First step.** Add the topology option to `generate_robot.py` and a
component test that collects, holds, and launches FUEL with one motor.

**Undecided.** Exact TOML parameter schema and hopper-retention geometry.

## ROBOT-REPO-1 — Ergonomic robot-repository distribution and workflow

**What it gives.** External robot repositories consume versioned talOS
releases without manual `local_path_override` pins, build-generated node
manifests, external `./sim.sh` configs, and prebuilt talOS artifacts.

**What exists today.** Robot repositories pin a local talOS checkout via
`local_path_override`; `sim.sh` refuses configs outside the talOS tree;
configs carry a checked-in manifest regenerated by `tools/sync_manifest.py`;
and every consumer builds talOS from source.

**Approach.** Tackle independently as needed: tagged releases / BCR or git
archive pins, Bazel-generated manifests, relaxing `sim.sh` to invoke a
robot repository's `//:sim` or external config, and prebuilt binaries.

**Chosen over.** Maintaining a monorepo with every season's robot inside
talOS.

**First step.** Decide which of the four capabilities gives teams the most
value first.

**Undecided.** Release cadence, artifact hosting, and whether `sim.sh`
remains talOS-local while robot repositories use `bazel run //:sim`.

## AIM-SOLVER-1 — `shot_solver` node consuming `talOS/aiming`

**What it gives.** Shoot-on-the-move targeting that reads `/pose_estimator/state`,
extrapolates by estimate age, and publishes `/shooter/target/aim` and
`/drivetrain/target/aim` using `talOS/aiming` (`ShotTable`, `TargetSolver`,
`ReadinessGate`; [aiming README](talOS/aiming/README.md)).

**What exists today.** The `talOS/aiming` library is implemented and tested
(REQ-DEV-16 to REQ-DEV-19), but no robot node calls it yet: the 2026 robot's
`ShooterTarget` has no hood angle, its `ChassisTarget` has no heading goal,
and autonomous spins the shooter at a fixed 60 rps.

**Approach.** Add a `shot_solver` producer node once a robot's shooter and
drivetrain target messages carry the required fields, backed by a measured
shot table and the producer row of the
[node test matrix](docs/TESTING.md#7-the-node-test-matrix).

**Chosen over.** Embedding aiming physics directly inside autonomous or
teleop nodes.

**First step.** Extend the target messages in the consuming robot repository
and collect a measured shot table.

**Undecided.** Hood/heading target schema and target-policy priority between
`aim`, `teleop`, and `auto`.

## CONTROL-EXT-1 — Additional routines, chassis composition, and coupled-mechanism permits

**What it gives.** Multi-routine autonomous libraries, simultaneous chassis
translation/rotation target composition, and generalized cross-mechanism
interlock permits.

**What exists today.** Each target lane owns one whole subsystem target per
mode; individual robots define their own routines and any mechanism
coordination directly.

**Approach.** Implement only when a concrete robot contract defines the
interlock or composition semantics and carries a requirement.

**Chosen over.** Building a speculative generic coordinator before a robot
needs one.

**First step.** Write the concrete robot requirement and interface contract.

**Undecided.** Permit granularity, failure-mode fallback, and lane ownership
rules.

## VISION-OPT-1 — Direction-aware mount covariance and Metal performance tuning

**What it gives.** Pose-estimator covariance that varies with viewing angle
and further GPU tuning of the macOS Metal AprilTag backend.

**What exists today.** `talOS/vision` provides isotropic/range-based
uncertainty and a working Metal backend that already leaves CPU headroom on
the Mac mini.

**Approach.** Profile on calibrated hardware under real match load first,
then introduce anisotropic mount covariance or kernel tuning only where
measurements justify the complexity.

**Chosen over.** Premature optimization before physical calibration data
exists.

**First step.** Collect calibrated match-load residual and Metal timing
profiles on the deployment Mac mini.

**Undecided.** Covariance parameterization and target frame-time budget.

## LOG-REPLAY-1 — Consumer-receipt/drop replay and schema migration adapters

**What it gives.** Replay of exact per-consumer receipt/drop histories and
automated decoding of older `.tlog` recordings across message-schema bumps.

**What exists today.** `talOS/events` replays recorded producer inputs
deterministically ([events README](talOS/events/README.md)) and refuses
mismatched schemas/protocol versions fail-closed.

**Approach.** Add optional consumer-drop fidelity or versioned schema
adapters when post-match debugging requires reading historical seasons'
logs with newer binaries.

**Chosen over.** Silent best-effort decoding, which masks layout mismatches.

**First step.** Specify which historical schema transitions must stay
decodable without checking out the recording's build revision.

**Undecided.** Adapter maintenance policy versus keeping tagged replay
binaries per competition build.

## STUDIO-EXT-1 — Studio live images, command publishing, and launcher-session replay

**What it gives.** Live camera image streaming, diagnostic command
publishing from Studio, and full multi-node launcher-session playback inside
Studio ([studio README](studio/README.md)).

**What exists today.** Studio is strictly read-only (REQ-SAFE-35) and
reviews recorded telemetry/events without live camera video or direct
actuation publishing.

**Approach.** Keep live competition viewing read-only; gate any diagnostic
command publishing behind an explicit bench/sim-only path that preserves
REQ-SAFE-35 for viewer builds.

**Chosen over.** Allowing arbitrary WebSocket writes into live robot topics.

**First step.** Separate live-image bandwidth budgeting from the radio
telemetry budget (`docs/DATA_FLOW.md`).

**Undecided.** Radio bandwidth caps for images and safety gating for any
bench-only command publisher.

## STUDIO-DECOUPLE-1 — Extract Studio policy from framework configuration and launcher

**What it gives.** Clean separation of Studio label, webroot, and bridge
launch configuration out of core `talOS/configuration` and `talOS/launcher`.

**What exists today.** `[studio]` config keys, webroot resolution, and
`--start-studio-bridge` supervision live directly inside `talOS/configuration`
and `talOS/launcher`.

**Approach.** Move Studio-specific config parsing and bridge wiring behind a
narrow plugin or companion manifest boundary once the Studio contract
stabilizes.

**Chosen over.** Duplicating config parsing in `studio_bridge` today while
the contract is still evolving.

**First step.** Audit every `[studio]` reference across `talOS/configuration`
and `talOS/launcher`.

**Undecided.** Boundary shape between `talos_bundle` and optional viewer
packages.
