"""Pose-estimator archetype BUILD, C++/Python node, test, and TOML templates."""

from .templates_cpp import (
    CC_TEST_FIXTURE_END,
    CC_TEST_HEAD,
    CC_TEST_RUNFILE,
)
from .templates_py import (
    PY_TEST_END,
    PY_TEST_SETUP,
)
from .templates_toml import (
    STANDALONE_SUBSYSTEM_TABLE,
    SUBSYSTEM_TABLE,
    TESTDATA_ROBOT_TABLE,
)

ESTIMATOR_MESSAGES_BUILD = """\
# The @NAME@'s topic. Its state is the shared geometry.PoseEstimate and its
# camera inputs are geometry.PoseObservation (@TALOS@//talOS/msgs:geometry), so the
# package declares no schema of its own. Consumers find the pose through
# config (telemetry's pose_topic), not through this package.
talos_messages(
    name = "messages",
    srcs = [],
    include_prefix = "@NAME@",
    topics = {
        "state": "/@NAME@/state",
    },
    deps = ["@TALOS@//talOS/msgs:geometry"],
)
"""

ESTIMATOR_DOC = """\
Reads geometry.PoseObservation from each camera node listed in `cameras`
(/<camera>/state) and publishes geometry.PoseEstimate on its own state
topic every tick. Each camera is read through a callback subscription,
which delivers every observation in sequence (a latest-value read would lose
all but the newest per tick); the callback queues at most 64 per camera (the
oldest is dropped and counted as rejected) and update() checks every queued
one. Only update() reads the queues, so the callback waits for the drain
before it (at-drain) instead of waking the node for every frame. As
generated it follows the most certain usable observation of the tick and is
valid while one arrived within observation_timeout_us; fuse odometry here
(for example wpimath's SwerveDrive4PoseEstimator or a GTSAM smoother, from
talOS's Python requirements). It drives nothing, so it runs whether the
robot is enabled or not."""

CC_ESTIMATOR_HEADER = """\
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

@INCLUDES@

namespace @NAME@ {

// A pose estimator.
@DOC@
class @PASCAL@ {
 public:
  using State = geometry::PoseEstimate;
  using Observation = geometry::PoseObservation;
  // Observations queued per camera between two update()s: the framework's
  // per-topic, per-drain delivery cap, over a second of a 60 fps camera.
  static constexpr std::size_t kMaxPendingObservations = 64;

  // The camera callbacks capture `this`: the node stays where it was built.
  @PASCAL@(const @PASCAL@&) = delete;
  @PASCAL@& operator=(const @PASCAL@&) = delete;
  @PASCAL@(@PASCAL@&&) = delete;
  @PASCAL@& operator=(@PASCAL@&&) = delete;

  explicit @PASCAL@(talos::Node& node);

  void update();

 private:
  // A fixed ring of the newest observations, oldest first: no allocation
  // after construction.
  struct Pending {
    std::array<Observation, kMaxPendingObservations> slots{};
    std::size_t head = 0;  // index of the oldest
    std::size_t count = 0;
  };

  void Queue(std::size_t camera, const Observation& o);

  talos::Node& node_;
  talos::Duration timeout_;
  std::vector<talos::Subscription<Observation>> cameras_;
  std::vector<Pending> pending_;  // per camera, in sequence
  talos::Publisher<State> state_;
  geometry::Pose2d pose_{};  // held while no usable observation arrives
  std::uint64_t sample_time_ns_{0};
  std::optional<talos::Time> last_accepted_;
  std::uint32_t accepted_{0};
  std::uint32_t rejected_{0};
};

}  // namespace @NAME@
"""

CC_ESTIMATOR_IMPL = """\
#include "@NAME@/@NAME@.h"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

@INCLUDES@

namespace @NAME@ {
namespace {

constexpr std::int64_t kDefaultObservationTimeoutUs = 500'000;

bool Usable(const geometry::PoseObservation& o) {
  for (const double v : {o.pose().x_m(), o.pose().y_m(), o.pose().yaw_rad(),
                         o.x_std_m(), o.y_std_m(), o.yaw_std_rad()}) {
    if (!std::isfinite(v)) return false;
  }
  return o.valid() && o.sample_time_ns() > 0 && o.x_std_m() > 0 &&
         o.y_std_m() > 0 && o.yaw_std_rad() > 0;
}

}  // namespace

@PASCAL@::@PASCAL@(talos::Node& node)
    : node_{node},
      timeout_{std::chrono::microseconds{node.param<std::int64_t>(
          "observation_timeout_us", kDefaultObservationTimeoutUs)}},
      state_{node.publish<State>(topics::kState)} {
  if (timeout_ <= talos::Duration::zero()) {
    throw std::invalid_argument(
        "@NAME@: observation_timeout_us must be positive");
  }
  const auto names = node.param<std::vector<std::string>>("cameras");
  pending_.resize(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    // The callback sees every observation in sequence. Only update() reads
    // the queue, so kAtDrain delivers them at the drain before update()
    // instead of waking the node for each camera frame.
    cameras_.push_back(node.subscribe<Observation>(
        "/" + names[i] + "/state",
        [this, i](const Observation& o) { Queue(i, o); }, talos::Wake::kAtDrain,
        {.optional = true}));
  }
}

void @PASCAL@::Queue(std::size_t camera, const Observation& o) {
  Pending& queue = pending_[camera];
  if (queue.count == kMaxPendingObservations) {  // drop the oldest
    queue.head = (queue.head + 1) % kMaxPendingObservations;
    --queue.count;
    ++rejected_;
  }
  queue.slots[(queue.head + queue.count) % kMaxPendingObservations] = o;
  ++queue.count;
}

void @PASCAL@::update() {
  std::optional<Observation> best;
  for (Pending& queue : pending_) {
    for (std::size_t k = 0; k < queue.count; ++k) {  // each counts once
      const Observation& o =
          queue.slots[(queue.head + k) % kMaxPendingObservations];
      if (!Usable(o)) {
        ++rejected_;
        continue;
      }
      ++accepted_;
      if (!best.has_value() ||
          o.x_std_m() + o.y_std_m() < best->x_std_m() + best->y_std_m()) {
        best = o;
      }
    }
    queue.count = 0;
  }
  if (best.has_value()) {
    pose_ = best->pose();
    sample_time_ns_ = best->sample_time_ns();
    last_accepted_ = node_.now();
  }
  const bool valid =
      last_accepted_.has_value() && node_.now() - *last_accepted_ <= timeout_;
  state_.send(State{sample_time_ns_, pose_, geometry::Twist2d{}, valid, false,
                    accepted_, rejected_});
}

}  // namespace @NAME@
"""

CC_ESTIMATOR_TEST = CC_TEST_HEAD + """\
using talos::testing::AllocationProbe;
using talos::testing::Sim;
using talos::testing::SimHardware;

""" + CC_TEST_RUNFILE + """
// The node test matrix for an observer (tools/check_node_matrix.py in the
// talos repository): the case names are the matrix's, which
// //tools:check_node_matrix looks for.
class @PASCAL@Test : public ::testing::Test {
 protected:
  using State = @PASCAL@::State;
  using Observation = @PASCAL@::Observation;

  // A camera's observation of (x, y), taken now.
  void Observe(const char* camera, double x, double y, bool valid = true,
               double std_m = 0.1) {
    sim.publish(
        std::string{"/"} + camera + "/state",
        Observation{static_cast<std::uint64_t>(sim.now().nanos()),
                    geometry::Pose2d{x, y, 0.5}, std_m, std_m, 0.05, 2, valid});
  }
""" + CC_TEST_FIXTURE_END + """\

TEST_F(@PASCAL@Test, PublishesFromALiveInput) {
  sim.step(20ms);
  Observe("@CAMERA_A@", 1.0, 2.0);
  sim.step(40ms);
  const State state = Latest();
  EXPECT_TRUE(state.valid());
  EXPECT_DOUBLE_EQ(state.pose().x_m(), 1.0);
  EXPECT_DOUBLE_EQ(state.pose().y_m(), 2.0);
  EXPECT_EQ(state.observation_accepted_count(), 1u);  // counted once
}

TEST_F(@PASCAL@Test, EstimatesWhileTheRobotIsDisabled) {
  hw.enable(false);  // nothing here is actuation-gated
  sim.step(20ms);
  Observe("@CAMERA_B@", 3.0, 1.0);
  sim.step(40ms);
  EXPECT_TRUE(Latest().valid());
  EXPECT_DOUBLE_EQ(Latest().pose().x_m(), 3.0);
}

// REQ-CONTRACT-25
TEST_F(@PASCAL@Test, StaleInputClearsValidity) {
  sim.step(20ms);
  Observe("@CAMERA_A@", 1.0, 2.0);
  sim.step(40ms);
  ASSERT_TRUE(Latest().valid());
  sim.step(600ms);  // past observation_timeout_us
  const State state = Latest();
  EXPECT_FALSE(state.valid());
  EXPECT_DOUBLE_EQ(state.pose().x_m(), 1.0);
}

TEST_F(@PASCAL@Test, RejectsUnusableObservations) {
  sim.step(20ms);
  Observe("@CAMERA_A@", 1.0, 2.0, /*valid=*/false);
  sim.step(40ms);
  Observe("@CAMERA_A@", 1.0, 2.0, true,
          std::numeric_limits<double>::quiet_NaN());
  sim.step(40ms);
  const State state = Latest();
  EXPECT_FALSE(state.valid());
  EXPECT_EQ(state.observation_rejected_count(), 2u);
  EXPECT_EQ(state.observation_accepted_count(), 0u);
}

TEST_F(@PASCAL@Test, ReadsOnlyTheListedCameras) {
  sim.step(20ms);
  Observe("@UNLISTED_CAMERA@", 1.0, 2.0);  // not in `cameras`
  sim.step(40ms);
  EXPECT_FALSE(Latest().valid());
  EXPECT_EQ(Latest().observation_accepted_count(), 0u);
}

TEST_F(@PASCAL@Test, CountsEveryObservationBetweenTicks) {
  sim.step(20ms);
  Observe("@CAMERA_A@", 1.0, 2.0);
  Observe("@CAMERA_A@", 1.0, 2.0, /*valid=*/false);
  Observe("@CAMERA_A@", 1.5, 2.0);
  sim.step(40ms);
  const State state = Latest();
  EXPECT_EQ(state.observation_accepted_count(), 2u);
  EXPECT_EQ(state.observation_rejected_count(), 1u);
}

// REQ-DEV-01: it follows the tick's most certain observation, from
// whichever camera: the certain one comes first in one tick and last in the
// next.
TEST_F(@PASCAL@Test, FollowsTheMostCertainObservation) {
  sim.step(20ms);
  Observe("@CAMERA_A@", 1.0, 2.0, true, /*std_m=*/0.5);
  Observe("@CAMERA_B@", 3.0, 4.0, true, /*std_m=*/0.05);
  sim.step(40ms);
  EXPECT_DOUBLE_EQ(Latest().pose().x_m(), 3.0);
  EXPECT_DOUBLE_EQ(Latest().pose().y_m(), 4.0);
  Observe("@CAMERA_A@", 5.0, 6.0, true, /*std_m=*/0.05);
  Observe("@CAMERA_B@", 7.0, 8.0, true, /*std_m=*/0.5);
  sim.step(40ms);
  EXPECT_DOUBLE_EQ(Latest().pose().x_m(), 5.0);
  EXPECT_DOUBLE_EQ(Latest().pose().y_m(), 6.0);
}

// REQ-DEV-01: a full queue keeps the newest kMaxPendingObservations and
// counts the dropped oldest as rejected. The first observation is the most
// certain of all, so following it would show it was kept; the rest grow
// more certain, so the node follows the newest.
TEST_F(@PASCAL@Test, FullQueueDropsTheOldest) {
  static_assert(@PASCAL@::kMaxPendingObservations == 64);
  sim.step(20ms);
  Observe("@CAMERA_A@", 0.0, 0.0, true, /*std_m=*/0.001);
  for (int i = 1; i <= 64; ++i) {
    const double x = i;
    Observe("@CAMERA_A@", x, 0.0, true, /*std_m=*/1.0 / x);
  }
  sim.step(40ms);
  const State state = Latest();
  EXPECT_DOUBLE_EQ(state.pose().x_m(), 64.0);
  EXPECT_EQ(state.observation_rejected_count(), 1u);
  EXPECT_EQ(state.observation_accepted_count(), 64u);
}

// REQ-CONTRACT-18
TEST(@PASCAL@Parameters, BadParameterFailsConstruction) {
  const struct {
    const char* key;
    const char* settings;  // [subsystems.@NAME@]
  } rows[] = {
      {"cameras", "observation_timeout_us = 500000"},
      {"cameras", "cameras = 3"},
      {"observation_timeout_us",
       "cameras = ['@CAMERA_A@']\\nobservation_timeout_us = 0"},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.settings);
    Sim sim = Sim::FromToml(
        std::string{"[robot]\\nperiod_us = 20000\\ncommand_timeout_us = 100000\\n"
                    "[subsystems.@NAME@]\\n"} +
        row.settings +
        "\\n[subsystems.@CHASSIS@.motors.@CHASSIS@_motor]\\n"
        "type = 'TalonFX'\\ncan_id = 1\\n");
    try {
      sim.add<@PASCAL@>("@NAME@");
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& error) {
      EXPECT_NE(std::string{error.what()}.find(row.key), std::string::npos)
          << error.what();
    }
  }
}

// REQ-RT-06: a tick that drains a queued observation, picks it and publishes
// the estimate allocates nothing.
TEST_F(@PASCAL@Test, UpdateDoesNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  sim.step(40ms);
  Observe("@CAMERA_A@", 1.0, 2.0);
  AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(Latest().observation_accepted_count(), 1u);
}

}  // namespace
}  // namespace @NAME@
"""

PY_ESTIMATOR_NODE = '''\
"""@PASCAL@: a pose estimator.

@DOC@
"""

import collections
import math

import talos
from @NAME@ import topics
from geometry.PoseEstimate import PoseEstimate
from geometry.PoseObservation import PoseObservation


def usable(o):
    values = (o.pose_x_m, o.pose_y_m, o.pose_yaw_rad, o.x_std_m, o.y_std_m,
              o.yaw_std_rad)
    return (o.valid and o.sample_time_ns > 0
            and all(map(math.isfinite, values))
            and min(o.x_std_m, o.y_std_m, o.yaw_std_rad) > 0)


# Observations queued per camera between two update()s: the framework's
# per-topic, per-drain delivery cap, over a second of a 60 fps camera.
MAX_PENDING_OBSERVATIONS = 64


class @PASCAL@:
    def __init__(self, node):
        self.node = node
        cameras = node.param("cameras")
        if (not isinstance(cameras, list)
                or not all(isinstance(c, str) and c for c in cameras)):
            raise ValueError(f"@NAME@: cameras must list camera node names, "
                             f"got {cameras!r}")
        # The callback sees every observation in sequence. Only update()
        # reads the queues, so AT_DRAIN delivers them at the drain before
        # update() instead of waking the node for each camera frame.
        self.pending = [collections.deque() for _ in cameras]
        for camera, queue in zip(cameras, self.pending):
            node.subscribe(PoseObservation, f"/{camera}/state",
                           callback=lambda o, q=queue: self.queue(q, o),
                           wake=talos.Wake.AT_DRAIN, optional=True)
        self.timeout_s = node.param("observation_timeout_us", 500_000) / 1e6
        if not self.timeout_s > 0:
            raise ValueError(
                "@NAME@: observation_timeout_us must be positive")
        self.state = node.publish(PoseEstimate, topics.STATE)
        self.pose = (0.0, 0.0, 0.0)  # held while no usable observation arrives
        self.sample_time_ns = 0
        self.last_accepted_s = None
        self.accepted = self.rejected = 0

    def queue(self, pending, observation):
        if len(pending) >= MAX_PENDING_OBSERVATIONS:
            pending.popleft()
            self.rejected += 1
        pending.append(observation)

    def update(self):
        best = None
        for pending in self.pending:
            for o in pending:  # each observation counts once
                if not usable(o):
                    self.rejected += 1
                    continue
                self.accepted += 1
                if best is None or (o.x_std_m + o.y_std_m
                                    < best.x_std_m + best.y_std_m):
                    best = o
            pending.clear()
        if best is not None:
            self.pose = (best.pose_x_m, best.pose_y_m, best.pose_yaw_rad)
            self.sample_time_ns = best.sample_time_ns
            self.last_accepted_s = self.node.now
        valid = (self.last_accepted_s is not None
                 and self.node.now - self.last_accepted_s <= self.timeout_s)
        x, y, yaw = self.pose
        self.state.send(sample_time_ns=self.sample_time_ns, pose_x_m=x,
                        pose_y_m=y, pose_yaw_rad=yaw, velocity_vx_mps=0.0,
                        velocity_vy_mps=0.0, velocity_omega_radps=0.0,
                        valid=valid, localized=False,
                        observation_accepted_count=self.accepted,
                        observation_rejected_count=self.rejected)
'''

PY_ESTIMATOR_TEST = '''\
"""Node tests: the class on talos.testing.Sim.

@PASCAL@Test is the node test matrix for an observer
(tools/check_node_matrix.py in the talos repository): the case names are the
matrix's, which talos's //tools:check_node_matrix looks for.
"""

import math
''' + PY_TEST_SETUP + '''
    def observe(self, camera, x, y, valid=True, std_m=0.1):
        """A camera's observation of (x, y), taken now."""
        self.sim.publish(
            PoseObservation, f"/{camera}/state",
            sample_time_ns=self.sim.now_ns, pose_x_m=x, pose_y_m=y,
            pose_yaw_rad=0.5, x_std_m=std_m, y_std_m=std_m, yaw_std_rad=0.05,
            tag_count=2, valid=valid)

    def state(self):
        return self.sim.latest(PoseEstimate, topics.STATE)

    def test_publishes_from_a_live_input(self):
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 1.0, 2.0)
        self.sim.step(0.04)
        state = self.state()
        self.assertTrue(state.valid)
        self.assertEqual((state.pose_x_m, state.pose_y_m), (1.0, 2.0))
        self.assertEqual(state.observation_accepted_count, 1)  # counted once

    def test_estimates_while_the_robot_is_disabled(self):
        self.hw.enable(False)  # nothing here is actuation-gated
        self.sim.step(0.02)
        self.observe("@CAMERA_B@", 3.0, 1.0)
        self.sim.step(0.04)
        self.assertTrue(self.state().valid)
        self.assertEqual(self.state().pose_x_m, 3.0)

    # REQ-CONTRACT-25
    def test_stale_input_clears_validity(self):
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 1.0, 2.0)
        self.sim.step(0.04)
        self.assertTrue(self.state().valid)
        self.sim.step(0.6)  # past observation_timeout_us
        self.assertFalse(self.state().valid)
        self.assertEqual(self.state().pose_x_m, 1.0)

    def test_rejects_unusable_observations(self):
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 1.0, 2.0, valid=False)
        self.sim.step(0.04)
        self.observe("@CAMERA_A@", 1.0, 2.0, std_m=math.nan)
        self.sim.step(0.04)
        state = self.state()
        self.assertFalse(state.valid)
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (0, 2))

    def test_reads_only_the_listed_cameras(self):
        self.sim.step(0.02)
        self.observe("@UNLISTED_CAMERA@", 1.0, 2.0)  # not in `cameras`
        self.sim.step(0.04)
        self.assertFalse(self.state().valid)
        self.assertEqual(self.state().observation_accepted_count, 0)

    def test_counts_every_observation_between_ticks(self):
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 1.0, 2.0)
        self.observe("@CAMERA_A@", 1.0, 2.0, valid=False)
        self.observe("@CAMERA_A@", 1.5, 2.0)
        self.sim.step(0.04)
        state = self.state()
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (2, 1))

    # REQ-DEV-01
    def test_follows_the_most_certain_observation(self):
        # It follows the tick's most certain observation, from whichever
        # camera: the certain one comes first in one tick and last in the
        # next.
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 1.0, 2.0, std_m=0.5)
        self.observe("@CAMERA_B@", 3.0, 4.0, std_m=0.05)
        self.sim.step(0.04)
        self.assertEqual((self.state().pose_x_m, self.state().pose_y_m),
                         (3.0, 4.0))
        self.observe("@CAMERA_A@", 5.0, 6.0, std_m=0.05)
        self.observe("@CAMERA_B@", 7.0, 8.0, std_m=0.5)
        self.sim.step(0.04)
        self.assertEqual((self.state().pose_x_m, self.state().pose_y_m),
                         (5.0, 6.0))

    # REQ-DEV-01
    def test_full_queue_drops_the_oldest(self):
        # A full queue keeps the newest MAX_PENDING_OBSERVATIONS (64) and
        # counts the dropped oldest as rejected. The first observation is
        # the most certain of all, so following it would show it was kept;
        # the rest grow more certain, so the node follows the newest.
        self.assertEqual(node_py.MAX_PENDING_OBSERVATIONS, 64)
        self.sim.step(0.02)
        self.observe("@CAMERA_A@", 0.0, 0.0, std_m=0.001)
        for i in range(1, 65):
            self.observe("@CAMERA_A@", float(i), 0.0, std_m=1.0 / i)
        self.sim.step(0.04)
        state = self.state()
        self.assertEqual(state.pose_x_m, 64.0)
        self.assertEqual((state.observation_accepted_count,
                          state.observation_rejected_count), (64, 1))

    # REQ-CONTRACT-18
    def test_bad_parameter_fails_construction(self):
        for key, settings in (
                ("cameras", "observation_timeout_us = 500000"),
                ("cameras", "cameras = 3"),
                ("observation_timeout_us",
                 'cameras = ["@CAMERA_A@"]\\nobservation_timeout_us = 0')):
            with self.subTest(settings=settings):
                sim = Sim.from_toml(
                    "[robot]\\nperiod_us = 20000\\n"
                    "command_timeout_us = 100000\\n"
                    f"[subsystems.@NAME@]\\n{settings}\\n"
                    "[subsystems.@CHASSIS@.motors.@CHASSIS@_motor]\\n"
                    'type = "TalonFX"\\ncan_id = 1\\n')
                with self.assertRaisesRegex((ValueError, talos.TalosError),
                                            key):
                    sim.add(node_py.@PASCAL@, "@NAME@")

''' + PY_TEST_END

ESTIMATOR_TESTDATA_ROBOT = """\
# @PASCAL@ test robot: the estimator and two cameras (the tests publish
# their observations).
""" + TESTDATA_ROBOT_TABLE + """
[subsystems.@NAME@]
period_us = @PERIOD@
cameras = ["@CAMERA_A@", "@CAMERA_B@"]
observation_timeout_us = 500000

# A robot config needs one motor; this stands in for the robot the
# estimator rides on.
[subsystems.@CHASSIS@.motors.@CHASSIS@_motor]
type = "TalonFX"
bus = "test"
can_id = 1
"""

ESTIMATOR_SUBSYSTEM_TOML = """\
# @PASCAL@ pose estimator, generated by @TALOS@//tools:new_subsystem. Parsed via the
# [[subsystems]] manifest in @CONFIG@.
# It owns no devices. Point consumers at it with config only, e.g.
# [studio] pose_topic = "/@NAME@/state".
""" + SUBSYSTEM_TABLE + """\
# Camera nodes, each publishing geometry.PoseObservation on /<name>/state.
cameras = []
# The estimate is invalid once no usable observation arrived for this long.
observation_timeout_us = 500000
"""

STANDALONE_ESTIMATOR_DEFAULTS_TOML = """\
# @PASCAL@ pose estimator defaults, shipped by the @@NAME@ repository.
""" + STANDALONE_SUBSYSTEM_TABLE + """\
cameras = []
observation_timeout_us = 500000
"""
