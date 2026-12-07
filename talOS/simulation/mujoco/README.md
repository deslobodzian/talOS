# MuJoCo

The [MuJoCo](https://mujoco.org) physics engine as a Bazel dependency
(`@mujoco//:mujoco`, 3.17.0 from source with root-only patches for three
undefined behaviours (`third_party/mujoco_*.patch`,
[INSTALL](../../../docs/INSTALL.md)), C engine `-O2` in every build by
`talos.bazelrc`; [why](../../../docs/METHODOLOGY.md#13-open-source-first)).
Only this package and its subpackages may depend on it, which
`tools/check_layers.py --source-only` enforces, so no node and not the RoboRIO
program links it.

Bit identity of the gateway's States (REQ-DEV-37,
`:gateway_bit_identity_test`) holds per host and build: the same binary,
thread and floating-point environment. It is not claimed across hosts: arm64
compilers contract `a*b+c` into a fused multiply-add, x86-64 ones do not
without `-mfma`, so a Mac and a Linux machine can produce different bits.

`arena/` holds a minimal synthetic 16 × 8 m test arena (`arena.xml`,
`ArenaRules`, `:sim_gateway`) used by talOS's own framework and example tests;
season-specific fields and game rules live in robot repositories and link into
a gateway binary through `talos_mujoco_gateway` (`//talOS/build:mujoco.bzl`).

## The MuJoCo gateway

`//talOS/simulation/mujoco:sim_gateway`, the MuJoCo gateway, stands in for the RoboRIO as
`sim_gateway --physics` does ([simulator](../README.md)), with a MuJoCo
world as the plant (REQ-DEV-37): the robot's MJCF model on a field model,
attached to `sim::PhysicsSimBackend` as its
[external plant](../../hardware/README.md#an-external-plant). The backend
stays the controller and electrical model; a motor that a model actuator of
the same name binds moves as the model moves, a motor no actuator binds
stays analytic, and a digital input with `sim_sensor` reads the model's
sensor. It runs the simulator's own program (`RunSimGateway`,
`talOS/simulation/gateway_main.h`) with `MujocoGatewayExtension`
(`gateway_extension.h`), so it describes and registers as the roster member
`sim_gateway` with the same `/sim/state` and `/sim/state/chassis` publications
and reports the `sim_gateway` program in its State; its target label differs,
and it also publishes `/sim/state/match`, `/sim/telemetry/pieces`,
`/sim/state/wheels`, and `/sim/state/vision` (below).

**The match.** Before the plant's first step the program adds the world
rules: the robot model's scripted shooters (below), if it has any, then the
gateway's `GameRules` (`game.h`), if the gateway links one (stock
`//talOS/simulation/mujoco:sim_gateway` links `:no_game_rules`; a robot
repository builds a custom gateway with `talos_mujoco_gateway`, below), made
with `[simulation.mujoco] seed`. The shooters come first, so a piece a shooter
launches is judged by the game at the exit in the same step. A contract the
model breaks (a shooter's missing exit, a field site the game needs) is a
config refusal, naming the element. Each tick, before the plant steps, the
rules get the tick's match input (`MatchInputOf`), and observe it at once
(`WorldRules::ObserveMatch`), so the period and match time follow it even on
a tick whose plant time rounds to no step: the Driver Station's
mode (its mode bits only while one is attached), the gateway's enable
(`driver_station::GatewayEnabled`: attached, enabled and not e-stopped),
the FMS alliance and the schedule clock once it has started
(`--mode-schedule`, `--schedule-start-file`). The Driver Station packets
carry the game's match time and game message as of the tick they are sent
on, after its steps (the gateway's `Stamp` hook); with no game they carry
0 and an empty message. After each tick the program writes
`/sim/state/match` (`sim.MatchState`, `talOS/hardware/sim.fbs`): the
game's report, the tick's node-clock time as `sample_time_ns` (the sample
time of the tick's State and of a Driver Station packet sent on it;
`/sim/state` of the same tick carries that less the plant's lag, up to
half a step, [`sim_gateway`](../README.md#true-world-and-injected-odometry-error))
and the scripted shooters' launches as `shots_count`; with no game, period
None and zero counts but the shots.
The topic is declared whatever the config, so the launcher's `--describe`
probe and the run agree. The same model, config, seed and tick times give
the same States and the same `/sim/state/match`.

**The game pieces** (REQ-DEV-43). A field model's contract: every free
body of it is a game piece, and all are of one radius. The pieces are the
model's free bodies other than the robot's root (the robot's other bodies
hang below it), in body order: on the test arena its 16 pieces, `piece_00` to
`piece_15`; on the flat carpet none. A field of more than 640, or of pieces
whose first geoms' bounding radii differ, is refused, naming the count or two
of the bodies. On the first tick and every round(50 ms / `[robot] period_us`)-th
after it (every 10th, 20 Hz, at 5 ms; 16.7 to 23.3 Hz over the gateway's 1 to
20 ms periods; `PiecesEveryTicks`), the program writes `/sim/telemetry/pieces`
(`sim.GamePieces`): `sample_time_ns` as `/sim/state/match`'s, the count,
the radius, each piece's body position (MuJoCo's `xpos`, as `float`) in the
field frame, and whether it is in play (`GameRules::InPlay`: the game rules
hold scored pieces and unused reserves out of play; with no game every piece is
in play). Only Studio's bridge reads it
([game pieces](../../../studio/bridge/README.md#game-pieces)); the telemetry
node observes state and status topics only, so the telemetry feed and its
recording carry no piece positions. It too is declared whatever the
config.

**Pre-compile perturbations, 6-DoF chassis, and wheel contacts** (REQ-DEV-53).
Before `mj_compile`, `MujocoPlant` applies CLI perturbation flags forwarded via
`SetPerturbations`: `--friction-scale` scales sliding friction (`friction[0]`)
on swerve wheel geoms (or high-priority colliding robot geoms when no swerve
modules exist, elevating wheel `priority` to at least 1 so MuJoCo 3.17.0
`mj_contactParam` takes friction exclusively from the wheel geom over
`carpet_robot`), `--mass-scale` scales robot subtree body masses and inertia
tensors proportionally, `--cg-offset-m` shifts the robot root's inertial
`ipos` (adopting the standalone compiled inertial first if the root inferred
inertia from geoms), and `--wheel-radius-scale` scales swerve wheel sphere
radii together with each module mount's `pos[2]` so wheel bottoms stay grounded
on the carpet. Every field is validated fail-closed before compiling; identity
perturbations make zero edits to the spec. On every step, `PlantChassis`
extracts full 6-DoF pose and twist (`x_m`, `y_m`, `z_m`, intrinsic ZYX
`roll_rad`, `pitch_rad`, continuous unwrapped `yaw_rad`, linear `vx/vy/vz_mps`,
and angular `wx/wy/wz_radps` with `omega_radps = wz_radps`), which the gateway
publishes on `/sim/state/chassis` (`sim.ChassisPose`). When the robot has
swerve modules (up to 8, discovered in deterministic body order),
`MujocoGatewayExtension` publishes `/sim/state/wheels` (`sim.WheelContacts`:
`steer_rad`, `wheel_speed_rps`, summed `mj_contactForce` `normal_force_n`, and
contact-plane tangential `slip_mps`, 0 when airborne) at the same 20 Hz cadence
as `/sim/telemetry/pieces` (`PiecesEveryTicks`).

**Vision ray occlusion** (REQ-DEV-54). When `[simulation.mujoco.vision]` is
configured (`field_layout` WPILib AprilTag JSON, `tag_size_m`, and up to 8
`cameras` subsystem names whose mount extrinsics live in
`[subsystems.<name>.camera]` with `[subsystems.<name>.mount]` fallback),
`MujocoGatewayExtension` hashes each camera node name with deterministic 32-bit
FNV-1a (`VisionCameraId`), transforms each camera origin through the full 6-DoF
chassis pose on every tick, and evaluates front-facing plus 5 deterministic CPU
`mj_ray` queries per tag (tag center and 4 corners in the tag's local YZ plane,
`geomgroup = {1, 1, 1, 0, 0, 0}` excluding `carpet_robot` group 3 and visual
sites group 4, `bodyexclude = robot_root_body`, `backing_clearance_m = 0.02` m).
Tags whose 5 rays are clear set bit `(id - 1)` in `/sim/state/vision`
(`sim.VisionVisibility`). Both `/sim/state/wheels` and `/sim/state/vision` are
declared in `Topics()` whatever the config so `--describe` and live runs agree.

**Static 3D scene export** (REQ-DEV-56). When `--sim-scene-out PATH` is passed,
`MujocoGatewayExtension::Configure` extracts static field structure primitives
(`contype & 1`, non-robot, non-plane `box`/`cylinder`/`sphere`/`capsule` geoms),
robot frame/bumper/wheel/module anchors, configured cameras, and field tags and
writes `PATH` atomically (`<PATH>.tmp` -> rename) matching
`studio/src/data/sim_scene.ts` (`version: 1`), trimming trailing field geoms if
needed so the file never exceeds 256 KiB (`kMaxSimSceneBytes`).

A config selects a gateway in `[robot] sim_gateway`
(`"//talOS/simulation/mujoco:sim_gateway"`,
`"@talos//talOS/simulation/mujoco:sim_gateway"`, or a robot repository's own
`talos_mujoco_gateway` target), and the launcher starts it under
`--sim --start-sim-gateway`
([launcher](../../launcher/README.md#lightweight-simulation-gateway)). The
model is the config's `[simulation.mujoco]`
([keys](../../hardware/README.md#configuration)); a config without it is
refused, naming `[simulation.mujoco] robot_model`, and `sim_gateway` given a
config with it prints that it ignores the table. When `[simulation.mujoco]
field_model` is set, the gateway loads that MJCF file directly; when it is
omitted or `""`, the gateway uses its built-in default field (resolved through
Bazel runfiles if `talos_mujoco_gateway` was given `field_model`), or a flat
carpet when it has none. A gateway with a default field whose binary is copied
without its runfiles is refused, naming the field.

### Custom gateways (`talos_mujoco_gateway`)

A robot repository supplies season-specific game rules and an optional default
field model without putting game code in `talOS/`. In `MODULE.bazel`, declare
`bazel_dep(name = "mujoco", version = "3.17.0")` (without `repo_name` aliasing
so `@mujoco` confinement stays verifiable):

```starlark
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@talos//talOS/build:mujoco.bzl", "talos_mujoco_gateway")

cc_library(
    name = "game_rules",
    srcs = ["rules.cc"],
    deps = [
        "@mujoco",
        "@talos//talOS/simulation/mujoco:game",
        "@talos//talOS/simulation/mujoco:world_rules",
    ],
)

talos_mujoco_gateway(
    name = "sim_gateway",
    rules = ":game_rules",
    field_model = ":field.xml",  # optional default when config omits field_model
    visibility = ["//visibility:public"],
)
```

The `rules` library defines `talos::simulation::mujoco::MakeGatewayGameRules(
const GameOptions&)` (declared in `game.h`), returning a `std::unique_ptr<
GameRules>` (or `nullptr` for no game rules). Unit tests of custom rules may
depend on the `testonly` target `@talos//talOS/simulation/mujoco:plant_testing`
to construct a `MujocoPlant` directly. Only those five plugin targets
(`:world_rules`, `:game`, `:no_game_rules`, `:gateway_runner`, and testonly
`:plant_testing`) are public; robot C++ nodes remain forbidden from depending
on them (`tools/check_layers.py`).

Under `tools/check_layers.py --root` (both full Bazel-query mode and
`--source-only`), a standalone robot
repository package may depend on `@mujoco` and the five public MuJoCo plugin
targets (and its C++ sources may include `talOS/simulation/mujoco/game.h`,
`talOS/simulation/mujoco/world_rules.h`, and in `*_test.cc`/`*_test.h` only
`talOS/simulation/mujoco/plant.h`) **only** when its `BUILD`/`BUILD.bazel`
loads and invokes `talos_mujoco_gateway` from `@talos//talOS/build:mujoco.bzl`
at top level, contains no node rule (`talos_cc_node`, `talos_py_node`,
`talos_cc_shared_node`) or unverified local macro, and exports no C++ library
or alias (`cc_library`, `cc_import`, `cc_shared_library`, `objc_library`,
`alias`) outside that package (`talos_mujoco_gateway` and `exports_files` may
stay externally visible). Every other package and `.bzl` file remains strictly
forbidden from referencing `@mujoco` or `talOS/simulation/mujoco` targets other
than `.xml` files and `:sim_gateway`.

### The test arena (`arena/`)

`talOS/simulation/mujoco/arena/` provides a self-contained 16 × 8 m test field
(`arena.xml`), synthetic `ArenaRules` (`:rules`), and a gateway binary
(`//talOS/simulation/mujoco/arena:sim_gateway`, built with
`talos_mujoco_gateway`) used by framework tests and `examples/mujoco_rig`. It
contains perimeter walls, a `0.565 m` overhead clearance bar (`overhead_bar`),
a blue target bin with `blue_goal` and `blue_goal_exit`, 8 staged pieces
(`piece_00..07`), and 8 reserve pieces (`piece_08..15`) parked outside the
floor for robot preloads (`preload_0..7`). `ArenaRules` walks
`None → Autonomous (20 s) → Teleop (140 s) → Ended`, scores downward crossings
of `blue_goal`, holds scored pieces out of play for 0.5 s before releasing them
at `blue_goal_exit`, and draws a deterministic game message (`"A"` or `"B"`)
from `SplitMix64(seed)`.

Its flags are `sim_gateway`'s, with these differences:

- `--physics` is implied and accepted;
- `--start-pose`, or without it the config's `[simulation.start_pose]`,
  also places the robot on the field;
- when the model owns the chassis (its root body has a free joint), a
  nonzero `--wheel-radius-error` or `--wheel-slip-gain` is refused, naming
  the flag, and so are `[simulation] wheel_radius_m`,
  `[[simulation.swerve_modules]]` and `[simulation.chassis]`, naming the
  key.

What the backend itself refuses when it binds the plant (a partly bound
follower chain, `[[simulation.mechanisms]]` or `[[simulation.hard_stops]]`
naming a bound motor, ...) is in the
[external plant](../../hardware/README.md#an-external-plant) section. Every
refusal, and every model the plant refuses, exits 1 before the socket opens,
naming the key, flag, file, element or actuator.

The model compiles before the gateway's socket and registry row exist, so
it counts against the launcher's start-up grace for a process with no
registry row; even a dense 500-piece field compiles in a small fraction of
it. On start the program prints `sim_gateway: backend=mujoco
start_pose=X,Y,YAW (SOURCE)`, the pose and where it came from
(`--start-pose`, `config` or `default`), with ` sleeping=on` after it when
`[simulation.mujoco] sleeping` is true (the default), and on its
first tick, after the gateway bound the plant, the binding table (below),
to stderr. While it runs it prints to stderr, at most
once a wall second each, the plant's clock when plant time was dropped
(time dilation: the host ran slower than real time, and the plant does not
catch up; [the plant's clock](../../hardware/README.md#an-external-plant)),
as `mujoco_gateway: time dilation, the host ran slower than real time: `
followed by the fields `sim_gateway` prints its clock in
([the format](../README.md#simulator)), and the count of overspeed
excursions (a bound rotor above 250 rps, logged, not fatal). In the plant and the extension, only these reports read the
wall clock. After `sim_gateway`'s
summary line it prints to stdout `mujoco_gateway: stepped_s=...
dropped_s=... dropped_ticks=... overspeed_excursions=... period=...
blue_points=... red_points=... shots=...`, the last four from the last
`/sim/state/match`.

A world that fails (see **Failure** below) puts every output in total loss
first; at the end of that tick the program prints the plant's clock and the
failure, naming the MuJoCo warning, and exits 1 without a summary.

[examples/mujoco_rig](../../../examples/mujoco_rig/README.md) is a robot
whose own nodes, under the launcher, shoot its preloads into the test arena's
target bin on `//talOS/simulation/mujoco/arena:sim_gateway`.

To check a model, run it for ten ticks and read the binding table:

```sh
bazel run //talOS/simulation/mujoco:sim_gateway -- \
  --config "$PWD/<robot>/main_processor/configuration/robot_sim.toml" \
  --duration-s 0.05
```

A file the model reads (a mesh, an included MJCF) that `robot_model_files`
or `field_model_files` does not list is not refused at config load, since
MuJoCo opens it; it is found from the source tree, and fails only where just
the listed files are, such as a `talos_sim_test`'s runfiles or a bundle. A
robot repository therefore gives its simulated config a `talos_sim_test`.

### Intended differences from `--physics`

Against the analytic `[[simulation.mechanisms]]` model of the same inertia a
bound motor matches within the bounds `gateway_differential_test` holds
(speeds within 0.5 % of free speed per tick, 0.6 % under a binding supply
limit, positions within |ω|h/2 + 0.5 %). These differ by design:

- hard stops: the model's joint range replaces `[[simulation.hard_stops]]`;
- regenerative current in deep overspeed is capped at the stator limit,
  also when a sagging battery lowers the voltage ceiling;
- a rotor-side inertia below h·b_em/2 has wrong transients (the binding
  table warns), though it stays stable;
- motor and CAN sensor samples are as old as the plant lags the sample
  time, up to half a step.

### When the host cannot hold real time

The gateway steps the plant to each tick's sample time, at most two steps a
tick, and drops what it cannot step; the `time dilation` lines and the
summary's `dropped_s` count it ([above](#the-mujoco-gateway);
[the plant's clock](../../hardware/README.md#an-external-plant)).
On hosts whose per-step wall time approaches half the tick period (for
example, a dense 500-piece field with every tree awake on macOS, where a
sleeping thread wakes on a slower clock), two steps overrun one 5 ms tick,
and the next tick needs two steps again, so the step cap drops ticks
repeatedly.

`[simulation.mujoco] sleeping = true` is the remedy: resting game pieces
sleep, and a step costs only what the awake trees cost (on a 500-piece field,
cutting wall time per 5 ms tick by roughly an order of magnitude). What it
changes:

- impacts remain deterministic per run bit for bit, though as chaotically
  sensitive to perturbation as moving a start pose by 1 µm;
- shot arcs and resting piece settlements are unchanged: pieces wake on
  contact, force, or rule/shooter repositioning, and sleep once at rest.

The default is on (`[simulation.mujoco] sleeping = true`); set
`sleeping = false` to keep every resting game piece awake.

## Collision contract

MuJoCo collides two geoms when `(contype1 & conaffinity2) ||
(contype2 & conaffinity1)`. Every field model and robot model used with the
MuJoCo gateway follows this bit contract:

| What | contype | conaffinity |
|---|---|---|
| field structure (walls, obstacles, scoring structures) | 1 | 0 |
| game pieces | 2 | 15 |
| robot geoms | 4 | 21 |
| `carpet_piece` (plane, condim 6, rolling friction 0.01 m) | 8 | 0 |
| `carpet_robot` (plane, condim 3, group 3) | 16 | 0 |
| visual only (markers, tags) | 0 | 0 |

Structure geoms typically carry `solmix="1000"` and `solref="0.01 1"` (twice
the 5 ms timestep) so stiff structure contacts prevent fast game pieces from
tunnelling, while robot geoms against `carpet_robot` mix equally with the
carpet's contact parameters. With no field model, the plant builds the two
carpet planes (`carpet_piece` and `carpet_robot`) with these same bits.

### Writing a robot model

A robot model is one MJCF file. Its worldbody holds exactly one body, the
root, and nothing else of its own (no geom, site, camera, light or frame):
the field is the world, and a robot with its own floor is refused, naming
the element. A robot model is self-contained: it compiles on its own and
names no field element, so one model runs on every field and on the flat
carpet. A model that does not compile alone is refused with MuJoCo's
message: a reference that does not resolve (an actuator on a misspelt joint
or tendon, a sensor on a missing site), which attaching would otherwise drop
without a word, or a reference to a field element (a `<pair>` with
`carpet_robot`, say).

A root with a `<freejoint/>` owns the chassis: the Pigeon2's yaw and yaw
rate and `/sim/state` come from the root body's own frame, and the analytic
chassis keys and flags above are refused. A root without one is welded at
the start pose. MuJoCo aligns a free joint with its body's centre of mass
and principal axes when the body has that one joint and no child body and
the joint asks for it (`align="true"`, or `align="auto"` with
`<compiler alignfree="true">`); that would move and turn the reported
chassis frame away from the model's origin, so it is refused, naming the
joint (fix: `align="false"`).

**Start pose.** The gateway's start pose (`--start-pose` when given, else
the config's `[simulation.start_pose]`, else (2, 2, 0);
[keys](../../hardware/README.md#configuration)) places a frame on the field
at (x, y) turned by the yaw; the root body's own `pos` and `quat` compose
after it. Config load refuses a `[simulation.start_pose]` off `[field]`'s
floor when `[field]` is set, and the gateway also checks it against the
compiled field's `field_centre` site (`[0, 2*cx] × [0, 2*cy]`) when present;
`--start-pose` is not checked against the field. A model authored at the
origin facing +x starts at the start pose, at its authored height.

**Units and names.** Each model compiles with its own `<compiler>`, so a
robot in radians keeps its angles on a field in degrees. The robot is
attached without a prefix: actuator names stay the talOS motor names, sensor
names stay the `sim_sensor` values, and field names are unchanged. A robot
name equal to any field name, of any element type, is refused, naming both.
Default classes may share names with the field's; each model's classes apply
to its own elements.

**Collision.** Every robot geom has `contype="4" conaffinity="21"`, or is
visual (`0`, `0`), per the [collision contract](#collision-contract): it then
rests on `carpet_robot` and meets field structure, game pieces and other robot
geoms. MuJoCo's default (1, 1) never touches `carpet_robot`, so such a geom
is refused, naming it; the fix is
`<default><geom contype="4" conaffinity="21"/></default>`. With no field
model, the world is the two carpets alone, with the same bits.

**Actuators.** Every actuator is a plain `<motor>` whose name is the talOS
motor it binds; an actuator that names no configured motor is refused. A
bound actuator has no `ctrlrange`, `forcerange`, `delay` or `nsample` of its
own (the emulated TalonFX limits voltage and torque), and drives a hinge or
slide joint or a tendon. Nothing may change its force after the motor's law:
a joint or tendon `actuatorfrcrange` and a joint's `actuatorgravcomp` on a
bound transmission are refused. A motor no actuator names stays analytic, as
under `--physics`. A config pushed later that changes a bound motor's
gearing or motor type is refused; restart the gateway with it.

**Gear.** The actuator's `gear` maps its joint or tendon to mechanism
radians, the shaft talOS's gearing (`rotor_to_sensor_ratio ×
sensor_to_mechanism_ratio`, G) ends at: `gear="1"` on a hinge that is the
mechanism; `gear` = 1/r on a slide or a tendon in metres driven by a drum or
pulley of radius r. The plant applies G: the rotor reads G·(length − length
at the reference pose)/2π rotations, absolute from the model's reference
configuration (a joint's `ref`, a tendon's rest length), so a CANcoder reads
the true angle of a joint that starts away from zero.

**Rotor inertia.** The rotor's inertia is the model's: give the actuator
`armature` = G²·J_rotor, in its own coordinate (mechanism radians). The
motor's no-load drag, G²·b_m, is added to the actuator's `damping` when the
model compiles; do not model it. The binding table gives each motor's
actuator, joint or tendon, G, J_act (the actuator's inertia at the reference
pose, 1/(moment·M⁻¹·moment), armature included) and J_rotor = J_act/G², with
a warning for a rotor-side inertia below h·b_em/2 (2.8e-5 kg·m² for a Kraken
X60 at 5 ms), whose transients would be wrong. J_act is the free-flight
value at the reference pose with no contacts, so a free chassis's own
mobility lowers it for a mechanism mounted on it. An actuator with no moment
at the reference pose (a tendon across its sled's travel) has its inertias
printed as unknown, and no warning. A 0.5 kg carriage on a slide geared 20
(a 5 cm drum) at G = 10, for example, has J_act = 0.5/20² = 0.00125 kg·m²
and J_rotor = 1.25e-5 kg·m²: light until its actuator carries the rotor's
armature.

**Torque.** Each tick the plant writes the emulated controller's output into
the bound actuator; at every MuJoCo step the torque is the winding's,
k_t/R·(V − k_e·ω) clamped to the stator or torque-current limit on either
side, at that step's rotor speed.

**Digital inputs.** `sim_sensor = "<name>"` names a sensor of the model:

- a `<rangefinder>` on a site, one ray along the site's +z measuring `dist`,
  with `cutoff` > 0: closed while 0 ≤ distance < cutoff (−1, nothing hit, is
  open; geoms of the site's own body are not seen);
- a `<touch>`: closed while there is contact force in its site's zone.

Any other sensor, or a missing one, is refused. An input reads the world as
of the start of the last 5 ms step (MuJoCo computes sensors before it
integrates), one step behind the rotors and the chassis.

**Scripted shooter.** A flywheel launches by rule, not by contact, which at
5 ms is not predictive (REQ-DEV-39). The model carries, per flywheel motor
`<motor>` (a `<motor>` actuator of that name on a hinge):

- a box site `<motor>_inlet`, the trigger volume;
- a site `<motor>_exit`, where a launched body's centre reappears, its +x
  axis the launch direction, outside the inlet and clear of robot geoms by
  the body's radius;
- `<numeric name="<motor>_shooter" data="efficiency contact_radius_m"/>`:
  the launched body's speed over the flywheel's surface speed, in (0, 1],
  and the flywheel's radius where it touches the body.

The joint's positive direction shoots, and the actuator's `gear` is
positive. `MakeScriptedShooters`
(`scripted_shooter.h`) finds every such motor in a compiled model and
returns them as one world rule (below), or none when no actuator carries any
part of the contract; the MuJoCo gateway adds it (the match, above). It
refuses, naming the motor and the element, a
missing site or numeric, a numeric without exactly two values, an
efficiency outside (0, 1] or a contact radius that is not positive, an inlet
that is not a box, a flywheel that is a slide or a tendon or whose
actuator's gear is not positive, a site that is
not on the flywheel's robot, a `*_inlet` site or `*_shooter` numeric with no
actuator of its motor's name (the suffixes are the contract's), and, when
attached, an exit inside its own inlet.

After each MuJoCo step it launches every free body outside the flywheel's
robot whose centre is inside the inlet, one shooter after another in
actuator order, bodies in index order:

- the body rolls between the flywheel and a fixed hood, so the flywheel's
  share of the impulse is (1 + β)/2 · m · v with β = I/(m r²), I the mean of
  the body's principal inertias and r below, and the flywheel joint's speed
  w drops by k·v, k = (1 + β)/2 · m · r_c / J, r_c the contact radius and J
  the joint's inertia (its subtree about the axis at the reference pose,
  plus the joint's armature and its actuator's armature times gear²,
  MuJoCo's `dof_M0`);
- the body leaves at the speed the launch leaves the flywheel with: v = η ·
  r_c · (w − k·v), so v = η · r_c · w / (1 + η · r_c · k), η the
  efficiency. The flywheel never reverses, the momentum the launch carries
  is what the flywheel loses, and the body's energy is at most η times what
  the flywheel loses;
- the body's centre moves to the exit; its linear velocity becomes the
  exit's own velocity (the robot may be moving and turning) plus v along
  the exit's +x; its angular velocity becomes the exit's plus v/r about the
  exit's +y (rolling), r its first geom's bounding radius (a sphere's
  radius; no geom: no rolling spin);
- a flywheel at rest or turning backward launches nothing: the body stays
  where the contacts hold it and goes once the flywheel turns forward, as a
  ball fed to a stopped wheel does;
- one body at a time: a body waits in the inlet while another body's centre
  is nearer the exit than their two radii;
- launches spaced in flight: a body also waits while, leaving at its launch
  velocity, it would come within their two radii plus 1 cm of the body this
  shooter launched last (moving on from its present position and velocity,
  both under gravity alone) before that body falls back to the exit's
  height, but never more than 0.5 s after that launch; on one arc this
  spaces launches at least (r₁ + r₂ + 1 cm) / (v·cos θ) apart, θ the exit's
  elevation, since the two are closest near the apex. Meanwhile the body
  rests in the inlet on the robot's contacts. The rule spaces a launch only
  from the same shooter's last launch (not from an earlier one, nor from
  another shooter's on the same robot), looks at that body only until it
  falls back to the exit's height, and after 0.5 s launches even while that
  body still blocks the path;
- not into the world: a body also waits while any of its geoms, moved with
  its centre to the exit, would overlap (a signed distance below zero,
  MuJoCo's `mj_geomDistance`) a geom it collides with by MuJoCo's
  contype/conaffinity filter that is not on the flywheel's robot: a field
  element such as an overhead clearance bar over a robot driving under it, the
  floor, another body. MuJoCo would otherwise throw it out of that geom. It
  waits, too, while its first step from the exit, (v + g·h)·h as MuJoCo
  integrates a body in flight, would cross such a geom, however thin (a
  plate it would pass through in one step, or end the step inside): each
  of its geoms' bounding sphere swept over that step, a capsule (exact for
  a sphere, larger than any other geom), is held to the
  same signed distance, and the capsule's axis is cast as a ray
  (`mju_rayGeom`, `mj_rayMesh`, `mj_rayHfield`; not into a plane, which
  the capsule meets as a half-space, nor an SDF) for a thin geom it
  pierces. The robot's own geoms are the model's to keep clear of the exit
  (above); a geom that collides with nothing, a `<contact><exclude>` and
  an explicit `<pair>` are not consulted, and with contacts or constraints
  disabled nothing holds it. The check runs only when a launch is
  otherwise due; it makes each of the body's geoms that capsule for its
  queries (type, size and bounding radius in the model, pose in the data)
  and puts everything back bit for bit, and each step a body waits for it
  counts in `ScriptedShooters::blocked_exits()`. A hold (the steps in a row
  in which it holds one of a shooter's bodies) is reported on the gateway's
  console once, after the tick it began in: `scripted shooter '<motor>':
  launch held from step <n>: body '<body>' at the exit would overlap geom
  '<geom>'; ...`, and once more after the tick it ended in, saying whether
  the shooter launched in that step (`ScriptedShooters::ReportHolds`), so a
  simulated match that scores less for it says why;
- a body is launched at most once per step, whichever shooter took it.

A body of the flywheel's own robot (its free root) is never launched, and
the shooter changes nothing but the launched body and the flywheel's speed.

**World rules.** What changes the world after a step besides physics is a
`WorldRules` (`world_rules.h`), added to the plant with
`MujocoPlant::AddRules` before its first `Step`; the MuJoCo gateway adds the
robot's scripted shooters, then the field's game. After each MuJoCo step
that passes the failure check below, the plant brings positions and
velocities up to the step's end (`mj_kinematics`, `mj_comPos`, `mj_comVel`;
not `mj_forward`, whose collision and constraint stages cost far more) and
runs every rule in the order added, with the match input last given to
`SetMatchInput`, which each rule has also observed when it was given
(`ObserveMatch`, before any step). A rule may write free joints' positions
and velocities, the velocity of a joint it names and the collision bits of
geoms its README names; a query may change what it reads and put it back
bit for bit before it returns, as the scripted shooter's exit check does.
A rule that reports a failure or throws stops the
world for good, as an unstable step does, with the rule's text. A rule's
`Attach` that leaves the world unstable (a bad position, velocity or
acceleration, a full arena) is refused by `AddRules`, naming the warning,
and fails the plant.

**Solver.** The robot's whole `<option>` and `<size>` are dropped when it is
attached: the field's win, MuJoCo prints a warning naming each field the
robot authored, and the robot's `<flag>`s are dropped without one. Then one
table replaces the field's solver settings: 5 ms step, CG, 20 iterations,
tolerance 1e-8, elliptic cone, `implicitfast`, sleeping as the config's
`[simulation.mujoco] sleeping` says (on by default; MuJoCo's tolerance
1e-3), automatic reset off, 64 MB arena. The field's other options, such as
gravity, stay. With sleeping on, a tree whose velocities stay under the
tolerance for 10 steps sleeps, and only when every tree in its contact
island can sleep, so a piece resting on the robot stays awake with it. A
sleeping tree is not integrated, and collides only with awake trees, until a contact with an awake tree, an applied force, or a
written position or velocity (MuJoCo compares each sleeping body's pose
with its `qpos` every step) wakes it, so the rules' and the scripted
shooter's writes wake what they move. A sleeping body's position and its
`qvel` (zero) are exact; its `cvel` and centre-of-mass quantities are left
from its last awake step, and nothing in the plant, the rules or the
shooter reads those for a piece. No robot tree sleeps: the plant sets
each to `mjSLEEP_NEVER` after compile (MuJoCo itself keeps only actuated
trees awake). [When the host cannot hold real
time](#when-the-host-cannot-hold-real-time) says what it changes.

**Failure.** An unstable step (a NaN or huge position, velocity,
acceleration or control) or a full arena stops the world for good, naming
the warning, the joint or actuator and the plant time: every output goes
neutral and the gateway exits 1. An error inside MuJoCo itself exits 1 with
a line naming the MuJoCo plant and MuJoCo's message. MuJoCo's log goes to
stderr only, never to `MUJOCO_LOG.TXT`.

### Tests

`plant_test` covers the plant alone, world rules' order, step numbers,
match input and failure included. `scripted_shooter_test` (REQ-DEV-39)
launches from a robot at rest and from one moving and turning, with the
flywheel's loss; never launches the robot; waits for a forward flywheel, a
clear exit and an exit clear of the world (inside an overhead bar, under the
floor, a radius from a box or the floor to 1 µm either side, a plate 10
µm to 2 cm thick anywhere its first step would cross and one 1 µm past
that step, ignoring the robot's own geoms and visuals) without leaving a
change in the model or the world while it waits, reporting each such hold once and its end; refuses each partial
contract; and repeats bit for bit with
no allocation. `gateway_differential_test` runs a
bound motor against the analytic model, tick for tick through two
`Gateway`s, with the bounds above. `gateway_bit_identity_test` (REQ-DEV-37)
assembles the world twice as the program does and ticks both at the same
jittered times with the same commands, a tick past the step cap, a device
reset and a supply fault: their encoded States are identical, and a 1 µs
change at one tick makes them differ. It does the same with the test arena,
`ArenaRules` and a robot whose scripted shooter launches a preload into the
blue target bin (REQ-DEV-39, REQ-DEV-40), comparing `/sim/state/match` too,
over a disabled, AUTO and TELEOP sequence: the periods come in order, the
launch scores in the step that launched it, each tick's Driver Station
stamp is that tick's match, the tick TELEOP starts on included, and
another seed draws the other game-specific message; with sleeping on,
two game runs also end in the same world, bit for bit, with the same trees
asleep. `sleeping_test` (REQ-DEV-37) holds sleeping on the test arena:
after 2 s at rest every resting piece sleeps and a robot with no actuator does
not, nor a welded robot's passive flap (at rest below `sleep_tolerance`),
a sleeping piece the robot strikes wakes in `tree_asleep` and moves, and with
`PlantModel::sleeping` left off resting pieces stay awake. `arena:rules_test`
and `scripted_shooter_test` also run with sleeping on: a parked piece is
asleep when its release comes and leaves its exit, and a sleeping body
launched flies on. `pieces_test` (REQ-DEV-43) holds `/sim/telemetry/pieces` to
the stepped model on the test arena, with a robot whose shooter launches a
preload that `ArenaRules` scores and parks: each piece at its body's position
exactly, the count and radius, a piece out of play exactly when the game holds
it, the 10th-tick rule and identical bytes from a second run; and a free-root
robot that is no piece, and the refusals of 641 pieces and of two radii.
`gateway_extension_test` holds the chassis-owner refusals, one per key
and flag, against a welded root that accepts them, and the match input
each Driver Station state gives. `fields_test` checks `field_model` loading,
bundled default field resolution, custom `GameRules` injection, and start-pose
floor bounds checking against the compiled world's `field_centre` site.
`match_state_test` (integration, REQ-DEV-40) runs `arena:sim_gateway` on the
test arena, sleeping on, through a mode schedule: `/sim/state/match` walks
None, AUTO and TELEOP counting down, each Driver Station packet carries the
time left and game message of its own tick's `/sim/state/match`, the first
TELEOP packet included, `/sim/telemetry/pieces` carries the 16 arena pieces on
every 10th tick, and the live registry row declares what `--describe` declares.
`mujoco_gateway_test` (integration) runs the program: `--describe` against
`sim_gateway --physics`'s, `/sim/state/match` and `/sim/telemetry/pieces`
aside; refusals from the extension, from the backend, from the plant's `Bind`
and from a scripted shooter's broken contract, each named on stderr; a model
file `robot_model_files` omits, against the same config where the file is; a
diverging model; a 10-tick (50 ms) run with `field_model`; and a run of
`arena:sim_gateway` using its bundled default field with `field_model` omitted.
`launcher_describe_test` (integration) runs the launcher's `--sim
--start-sim-gateway --describe-only` on a config naming the program: the graph
is accepted with no error diagnostics, with the `sim_gateway` member described
and `/sim/state`, `/sim/state/chassis`, `/sim/state/match`,
`/sim/state/wheels`, `/sim/state/vision`, and `/sim/telemetry/pieces` (8 slots)
among its endpoints. `testdata/` holds small models and configs (an arm on a
welded root, a free-root rover with a rangefinder input, a model reading an
unlisted mesh).
