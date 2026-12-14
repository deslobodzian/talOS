// The C ABI drives the same Node, Driver Station, Target lanes, and Sim a C++
// node does: these tests build nodes purely through it, the way the Python
// binding does.

#include "talOS/node_api/node_api.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "talOS/node_api/node_api_test_support.h"

namespace {

using talos::node_api::testing::kFloatSchema;
using talos::node_api::testing::kMs;
using talos::node_api::testing::kRobotToml;
using talos::node_api::testing::NodeApi;

struct Value {
  double x;
  int64_t stamp;
};

// Value's schema identity, as a binding passes its message class's.
constexpr TalosSchema kValueSchema{"node_api_test.Value", 0x0123456789abcdefULL,
                                   nullptr, 0};

// Relays /relay/in to /relay/out, scaled by its `gain` parameter.
struct Relay {
  TalosNode* node = nullptr;
  int64_t in = -1;
  int64_t out = -1;
  double gain = 0;
  int callbacks = 0;
  bool fail_update = false;
};

int32_t RelayUpdate(void* user) {
  auto& r = *static_cast<Relay*>(user);
  if (r.fail_update) return 1;
  if (talos_subscription_has_value(r.node, r.in) != 1) return 0;
  const auto* in =
      static_cast<const Value*>(talos_subscription_value(r.node, r.in));
  const Value out{in->x * r.gain, talos_node_now_ns(r.node)};
  return talos_publisher_send(r.node, r.out, &out, sizeof out) == 1 ? 0 : 1;
}

int32_t RelayMessage(const void* data, uint32_t size, void* user) {
  EXPECT_EQ(size, sizeof(Value));
  EXPECT_NE(data, nullptr);
  ++static_cast<Relay*>(user)->callbacks;
  return 0;
}

int32_t BuildRelay(TalosNode* node, void* user) {
  auto& r = *static_cast<Relay*>(user);
  r.node = node;
  TalosParam gain{};
  if (talos_node_param(node, "gain", TALOS_PARAM_DOUBLE, 1, &gain) != 1) {
    return 1;
  }
  r.gain = gain.number;
  r.in = talos_node_subscribe(node, "/relay/in", sizeof(Value), &kValueSchema,
                              0, TALOS_WAKE_ON_PUBLISH, &RelayMessage, &r);
  r.out = talos_node_publish(node, "/relay/out", sizeof(Value), &kValueSchema);
  if (r.in < 0 || r.out < 0) return 1;
  return talos_node_set_update(node, &RelayUpdate, &r);
}

TEST_F(NodeApi, NodeSubscribesPublishesAndTicks) {
  Relay relay;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildRelay, &relay);
  ASSERT_NE(node, nullptr) << talos_last_error();
  EXPECT_EQ(talos_subscription_has_value(node, relay.in), 0);
  EXPECT_EQ(talos_subscription_fresh(node, relay.in, -1), 0);

  const Value in{4.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/relay/in", &in, sizeof in), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 25 * kMs), TALOS_OK) << talos_last_error();

  EXPECT_EQ(talos_node_tick(node), 2u);
  EXPECT_EQ(relay.callbacks, 1);
  EXPECT_EQ(talos_subscription_has_value(node, relay.in), 1);
  EXPECT_EQ(talos_subscription_fresh(node, relay.in, -1), 1);
  EXPECT_EQ(talos_subscription_fresh(node, relay.in, 1 * kMs), 0);
  EXPECT_GT(talos_subscription_age_ns(node, relay.in), 20 * kMs);
  EXPECT_EQ(talos_subscription_updated(node, relay.in), 0);  // seen at tick 1

  Value out{};
  ASSERT_EQ(talos_sim_latest_raw(sim_, "/relay/out", &out, sizeof out), 1);
  EXPECT_DOUBLE_EQ(out.x, 10.0);
  EXPECT_EQ(out.stamp, 20 * kMs);
  EXPECT_EQ(talos_sim_now_ns(sim_), 25 * kMs);
}

// A second node on /relay/out with a same-size type of another schema.
struct Impostor {
  int64_t in = -1;
};

int32_t BuildImpostor(TalosNode* node, void* user) {
  constexpr TalosSchema kOther{"node_api_test.Other", 0xbadULL, nullptr, 0};
  auto& i = *static_cast<Impostor*>(user);
  i.in = talos_node_subscribe(node, "/relay/out", sizeof(Value), &kOther, 0,
                              TALOS_WAKE_ON_PUBLISH, nullptr, nullptr);
  return i.in < 0 ? 1 : 0;
}

// Records the node time of each /waiter/in message its at-drain callback
// hears, and what a subscription with an undefined wake returned.
struct Waiter {
  TalosNode* node = nullptr;
  std::vector<int64_t> heard_ns;
  int64_t refused = 0;
  std::string refusal;
};

int32_t WaiterMessage(const void* /*data*/, uint32_t /*size*/, void* user) {
  auto& w = *static_cast<Waiter*>(user);
  w.heard_ns.push_back(talos_node_now_ns(w.node));
  return 0;
}

int32_t WaiterUpdate(void* /*user*/) { return 0; }

int32_t BuildWaiter(TalosNode* node, void* user) {
  auto& w = *static_cast<Waiter*>(user);
  w.node = node;
  w.refused = talos_node_subscribe(node, "/waiter/other", sizeof(Value),
                                   &kValueSchema, 0, 2, &WaiterMessage, &w);
  w.refusal = talos_last_error();
  if (talos_node_subscribe(node, "/waiter/in", sizeof(Value), &kValueSchema, 0,
                           TALOS_WAKE_AT_DRAIN, &WaiterMessage, &w) < 0) {
    return 1;
  }
  return talos_node_set_update(node, &WaiterUpdate, &w);
}

// TALOS_WAKE_AT_DRAIN keeps the callback but wakes nothing: a message
// published between ticks reaches it at the next tick's drain (10 ms), not
// at its publication (2 ms). A wake the enum lacks is refused, naming it.
// REQ-RT-19
TEST_F(NodeApi, AnAtDrainCallbackHearsAMessageAtTheNextTick) {
  Waiter waiter;
  ASSERT_NE(talos_sim_add(sim_, "waiter", &BuildWaiter, &waiter), nullptr)
      << talos_last_error();
  EXPECT_EQ(waiter.refused, -1);
  EXPECT_NE(waiter.refusal.find("wake"), std::string::npos) << waiter.refusal;

  ASSERT_EQ(talos_sim_step(sim_, 2 * kMs), TALOS_OK) << talos_last_error();
  const Value in{1.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/waiter/in", &in, sizeof in),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 7 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_TRUE(waiter.heard_ns.empty()) << "the publication woke the node";
  ASSERT_EQ(talos_sim_step(sim_, 2 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(waiter.heard_ns, std::vector<int64_t>{10 * kMs});
}

// REQ-RT-19: TALOS_WAKE_ON_PUBLISH on a timed node (10 ms update()) wakes the
// node at publication time (2 ms), before the 10 ms tick, without running
// update() early.
TEST_F(NodeApi, AnOnPublishCallbackWakesATimedNodeBeforeItsTick) {
  struct Prompt {
    TalosNode* node = nullptr;
    std::vector<int64_t> heard_ns;
    int updates = 0;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& p = *static_cast<Prompt*>(user);
    p.node = node;
    const auto on_msg = [](const void* /*data*/, uint32_t /*size*/,
                           void* ctx) -> int32_t {
      auto& self = *static_cast<Prompt*>(ctx);
      self.heard_ns.push_back(talos_node_now_ns(self.node));
      return 0;
    };
    const auto on_update = [](void* ctx) -> int32_t {
      ++static_cast<Prompt*>(ctx)->updates;
      return 0;
    };
    if (talos_node_subscribe(node, "/prompt/in", sizeof(Value), &kValueSchema,
                             0, TALOS_WAKE_ON_PUBLISH, on_msg, &p) < 0) {
      return 1;
    }
    return talos_node_set_update(node, on_update, &p);
  };

  Prompt prompt;
  ASSERT_NE(talos_sim_add(sim_, "prompt", build, &prompt), nullptr)
      << talos_last_error();
  ASSERT_EQ(talos_sim_step(sim_, 2 * kMs), TALOS_OK) << talos_last_error();
  const Value in{1.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/prompt/in", &in, sizeof in),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 1 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(prompt.heard_ns, std::vector<int64_t>{2 * kMs});
  EXPECT_EQ(prompt.updates, 0);

  ASSERT_EQ(talos_sim_step(sim_, 8 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(prompt.updates, 1);
  EXPECT_EQ(prompt.heard_ns, std::vector<int64_t>{2 * kMs});
}

TEST_F(NodeApi, ATopicRefusesAnEndpointOfAnotherSchema) {
  Relay relay;
  ASSERT_NE(talos_sim_add(sim_, "relay", &BuildRelay, &relay), nullptr);
  Impostor impostor;
  EXPECT_EQ(talos_sim_add(sim_, "impostor", &BuildImpostor, &impostor),
            nullptr);
  EXPECT_EQ(talos_node_publish(nullptr, "/x/state", 8, nullptr), -1);
}

// REQ-CONTRACT-13: Schema accepts bfbs == nullptr with bfbs_size == 0 without
// constructing std::string(nullptr, 0) (UB), accepts non-empty bfbs, and
// refuses null schema, null name, or null bfbs with nonzero size.
TEST_F(NodeApi, SchemaValidatesNullFieldsAndEmptyBfbs) {
  struct Probe {
    int64_t null_schema = 0;
    int64_t null_name = 0;
    int64_t null_bfbs_nonzero = 0;
    std::string null_bfbs_error;
    int64_t empty_bfbs = -1;
    int64_t non_empty_bfbs = -1;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& p = *static_cast<Probe*>(user);
    p.null_schema =
        talos_node_publish(node, "/probe/a", sizeof(Value), nullptr);
    constexpr TalosSchema kNullName{nullptr, 1u, nullptr, 0};
    p.null_name =
        talos_node_publish(node, "/probe/b", sizeof(Value), &kNullName);
    constexpr TalosSchema kNullBfbsNonZero{"node_api_test.Bad", 1u, nullptr, 4};
    p.null_bfbs_nonzero =
        talos_node_publish(node, "/probe/c", sizeof(Value), &kNullBfbsNonZero);
    p.null_bfbs_error = talos_last_error();
    constexpr TalosSchema kEmptyBfbs{"node_api_test.Empty", 2u, nullptr, 0};
    p.empty_bfbs =
        talos_node_publish(node, "/probe/d", sizeof(Value), &kEmptyBfbs);
    static constexpr uint8_t kBfbsBytes[4] = {'B', 'F', 'B', 'S'};
    constexpr TalosSchema kWithBfbs{"node_api_test.WithBfbs", 3u, kBfbsBytes,
                                    sizeof kBfbsBytes};
    p.non_empty_bfbs =
        talos_node_publish(node, "/probe/e", sizeof(Value), &kWithBfbs);
    return 0;
  };
  Probe probe;
  ASSERT_NE(talos_sim_add(sim_, "probe", build, &probe), nullptr)
      << talos_last_error();
  EXPECT_EQ(probe.null_schema, -1);
  EXPECT_EQ(probe.null_name, -1);
  EXPECT_EQ(probe.null_bfbs_nonzero, -1);
  EXPECT_NE(probe.null_bfbs_error.find("bfbs"), std::string::npos)
      << probe.null_bfbs_error;
  EXPECT_GE(probe.empty_bfbs, 0);
  EXPECT_GE(probe.non_empty_bfbs, 0);
}

TEST_F(NodeApi, ParamsRejectMissingAndMistypedValues) {
  Relay relay;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildRelay, &relay);
  ASSERT_NE(node, nullptr) << talos_last_error();

  TalosParam p{};
  ASSERT_EQ(talos_node_param(node, "label", TALOS_PARAM_ANY, 1, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_STRING);
  EXPECT_STREQ(p.string, "left");
  EXPECT_EQ(talos_node_param(node, "absent", TALOS_PARAM_INT, 0, &p), 0);
  EXPECT_EQ(talos_node_param(node, "absent", TALOS_PARAM_ANY, 1, &p),
            TALOS_ERR);
  EXPECT_EQ(talos_node_param(node, "label", TALOS_PARAM_BOOL, 0, &p),
            TALOS_ERR);
}

// A path that does not fit with its NUL is refused, never truncated, so a
// binding cannot open a prefix of the configured file.
// REQ-CONTRACT-14 REQ-CONTRACT-31
TEST(NodeApiTrajectory, PathCopiesWholeOrNotAtAll) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  ASSERT_NE(tmp, nullptr);
  const std::string traj = std::string{tmp} + "/two_piece.traj";
  std::ofstream{traj} << "{}\n";
  const std::string toml = std::string{kRobotToml} +
                           "[subsystems.relay.trajectories]\ntwo_piece = \"" +
                           traj + "\"\n";
  TalosSim* sim = talos_sim_from_toml(toml.c_str());
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Relay relay;
  TalosNode* node = talos_sim_add(sim, "relay", &BuildRelay, &relay);
  ASSERT_NE(node, nullptr) << talos_last_error();

  std::vector<char> out(traj.size() + 1, 'x');
  EXPECT_EQ(talos_node_trajectory_path(node, "two_piece", out.data(),
                                       static_cast<uint32_t>(traj.size())),
            TALOS_ERR);
  EXPECT_EQ(std::string(out.begin(), out.end()), std::string(out.size(), 'x'));
  ASSERT_EQ(talos_node_trajectory_path(node, "two_piece", out.data(),
                                       static_cast<uint32_t>(out.size())),
            TALOS_OK)
      << talos_last_error();
  EXPECT_STREQ(out.data(), traj.c_str());
  talos_sim_destroy(sim);
}

TEST_F(NodeApi, ListParamsComeBackAsCountedArrays) {
  Relay relay;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildRelay, &relay);
  ASSERT_NE(node, nullptr) << talos_last_error();

  TalosParam p{};
  for (int32_t kind :
       {TALOS_PARAM_STRING_LIST, TALOS_PARAM_LIST, TALOS_PARAM_ANY}) {
    ASSERT_EQ(talos_node_param(node, "cameras", kind, 1, &p), 1)
        << talos_last_error();
    EXPECT_EQ(p.kind, TALOS_PARAM_STRING_LIST);
    ASSERT_EQ(p.count, 2u);
    EXPECT_STREQ(p.strings[0], "front");
    EXPECT_STREQ(p.strings[1], "back");
  }
  for (int32_t kind :
       {TALOS_PARAM_DOUBLE_LIST, TALOS_PARAM_LIST, TALOS_PARAM_ANY}) {
    ASSERT_EQ(talos_node_param(node, "offsets_m", kind, 1, &p), 1)
        << talos_last_error();
    EXPECT_EQ(p.kind, TALOS_PARAM_DOUBLE_LIST);
    ASSERT_EQ(p.count, 2u);
    EXPECT_DOUBLE_EQ(p.numbers[0], 0.5);
    EXPECT_DOUBLE_EQ(p.numbers[1], 1.0);  // integer converted
  }
  ASSERT_EQ(talos_node_param(node, "none", TALOS_PARAM_STRING_LIST, 1, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_STRING_LIST);
  EXPECT_EQ(p.count, 0u);
  ASSERT_EQ(talos_node_param(node, "none", TALOS_PARAM_LIST, 1, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_DOUBLE_LIST);
  EXPECT_EQ(p.count, 0u);
  EXPECT_EQ(talos_node_param(node, "absent", TALOS_PARAM_LIST, 0, &p), 0);
  EXPECT_EQ(p.count, 0u);

  EXPECT_EQ(talos_node_param(node, "mixed", TALOS_PARAM_ANY, 1, &p), TALOS_ERR);
  EXPECT_EQ(talos_node_param(node, "cameras", TALOS_PARAM_DOUBLE_LIST, 0, &p),
            TALOS_ERR);
  EXPECT_EQ(talos_node_param(node, "label", TALOS_PARAM_LIST, 0, &p),
            TALOS_ERR);
}

TEST_F(NodeApi, FailingCallbackStopsTheStep) {
  Relay relay;
  ASSERT_NE(talos_sim_add(sim_, "relay", &BuildRelay, &relay), nullptr);
  relay.fail_update = true;
  EXPECT_EQ(talos_sim_step(sim_, 15 * kMs), TALOS_ERR);
}

TEST_F(NodeApi, RegistrationFailureFailsTheAdd) {
  Relay relay;
  auto build = [](TalosNode*, void*) -> int32_t { return 1; };
  EXPECT_EQ(talos_sim_add(sim_, "relay", build, &relay), nullptr);
}

// REQ-SAFE-27: talos_node_publish and talos_node_publish_bytes refuse any
// /hw/request topic at construction, direct or remapped.
TEST(NodeApiHardwareRequest, PublishAndPublishBytesRefuseHardwareRequestTopic) {
  TalosSim* sim = talos_sim_from_toml(R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.plain]
[subsystems.bytes]
[subsystems.remapped.remap]
state = "/hw/request/remapped"
[subsystems.remapped_bytes.remap]
frames = "/hw/request/remapped_bytes"

[subsystems.roller.motors.wheel]
can_id = 1
)");
  ASSERT_NE(sim, nullptr) << talos_last_error();

  auto build_plain = [](TalosNode* node, void*) -> int32_t {
    return talos_node_publish(node, "/hw/request/plain", sizeof(Value),
                              &kValueSchema) < 0
               ? 1
               : 0;
  };
  auto build_bytes = [](TalosNode* node, void*) -> int32_t {
    return talos_node_publish_bytes(node, "/hw/request/bytes", 64, 16, 1, 0) < 0
               ? 1
               : 0;
  };
  auto build_remapped = [](TalosNode* node, void*) -> int32_t {
    return talos_node_publish(node, "state", sizeof(Value), &kValueSchema) < 0
               ? 1
               : 0;
  };
  auto build_remapped_bytes = [](TalosNode* node, void*) -> int32_t {
    return talos_node_publish_bytes(node, "frames", 64, 16, 1, 0) < 0 ? 1 : 0;
  };

  for (const auto& [name, factory] :
       {std::pair<const char*, TalosFactory>{"plain", build_plain},
        std::pair<const char*, TalosFactory>{"bytes", build_bytes},
        std::pair<const char*, TalosFactory>{"remapped", build_remapped},
        std::pair<const char*, TalosFactory>{"remapped_bytes",
                                             build_remapped_bytes}}) {
    SCOPED_TRACE(name);
    EXPECT_EQ(talos_sim_add(sim, name, factory, nullptr), nullptr);
    const std::string err = talos_last_error();
    EXPECT_NE(err.find("/hw/request"), std::string::npos) << err;
  }
  talos_sim_destroy(sim);
}

TEST_F(NodeApi, RemoveAndMidRunAddRestartNodeAtCurrentSimTime) {
  Relay first;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildRelay, &first);
  ASSERT_NE(node, nullptr) << talos_last_error();
  const Value in1{4.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/relay/in", &in1, sizeof in1),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 25 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_node_tick(node), 2u);
  ASSERT_EQ(first.callbacks, 1);

  EXPECT_EQ(talos_sim_remove(nullptr, "relay"), TALOS_ERR);
  EXPECT_EQ(talos_sim_remove(sim_, nullptr), TALOS_ERR);
  EXPECT_EQ(talos_sim_remove(sim_, "missing"), TALOS_ERR);
  ASSERT_EQ(talos_sim_remove(sim_, "relay"), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_sim_remove(sim_, "relay"), TALOS_ERR);
  EXPECT_EQ(talos_sim_node(sim_, "relay"), nullptr);

  // Messages published while removed must not reach the old or new instance.
  const Value while_stopped{6.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/relay/in", &while_stopped,
                                  sizeof while_stopped),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(first.callbacks, 1);
  ASSERT_EQ(talos_sim_now_ns(sim_), 35 * kMs);

  // Re-adding mid-run starts at sim now (35 ms) with no catch-up ticks and no
  // pre-attach messages.
  Relay second;
  TalosNode* restarted = talos_sim_add(sim_, "relay", &BuildRelay, &second);
  ASSERT_NE(restarted, nullptr) << talos_last_error();
  EXPECT_EQ(talos_node_now_ns(restarted), 35 * kMs);
  EXPECT_EQ(talos_node_tick(restarted), 0u);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_node_tick(restarted), 1u);
  EXPECT_EQ(second.callbacks, 0);
  EXPECT_EQ(talos_subscription_has_value(restarted, second.in), 0);

  // A new message published after attach drives the restarted node normally.
  const Value in2{8.0, 0};
  ASSERT_EQ(talos_sim_publish_raw(sim_, "/relay/in", &in2, sizeof in2),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(second.callbacks, 1);
  Value out{};
  ASSERT_EQ(talos_sim_latest_raw(sim_, "/relay/out", &out, sizeof out), 1);
  EXPECT_DOUBLE_EQ(out.x, 20.0);
  EXPECT_EQ(out.stamp, 55 * kMs);

  // Re-entrant remove/add from inside talos_sim_step returns TALOS_ERR.
  struct Reenter {
    TalosSim* sim = nullptr;
    int32_t remove_result = TALOS_OK;
    TalosNode* add_result = nullptr;
  } reenter{sim_};
  auto build_reenter = [](TalosNode* n, void* u) -> int32_t {
    return talos_node_set_update(
        n,
        [](void* ctx) -> int32_t {
          auto& r = *static_cast<Reenter*>(ctx);
          r.remove_result = talos_sim_remove(r.sim, "relay");
          r.add_result = talos_sim_add(
              r.sim, "extra", [](TalosNode*, void*) { return 0; }, nullptr);
          return 0;
        },
        u);
  };
  ASSERT_NE(talos_sim_add(sim_, "reenter", build_reenter, &reenter), nullptr)
      << talos_last_error();
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(reenter.remove_result, TALOS_ERR);
  EXPECT_EQ(reenter.add_result, nullptr);
}

struct ByteSender {
  TalosNode* node = nullptr;
  int64_t out = -1;
  int32_t last_sent = -1;
};

int32_t BuildByteSender(TalosNode* node, void* user) {
  auto& b = *static_cast<ByteSender*>(user);
  b.node = node;
  b.out = talos_node_publish_bytes(node, "frames", 4, 16, 1, 1);
  if (b.out < 0) return 1;
  return talos_node_set_update(
      node,
      [](void* u) -> int32_t {
        auto& sender = *static_cast<ByteSender*>(u);
        const uint8_t payload[3] = {
            1, 2, static_cast<uint8_t>(talos_node_tick(sender.node))};
        sender.last_sent = talos_byte_publisher_send(sender.node, sender.out,
                                                     payload, sizeof payload);
        return sender.last_sent < 0 ? 1 : 0;
      },
      &b);
}

TEST_F(NodeApi, PublishesVariableLengthBytesAndQueriesLatest) {
  ByteSender sender;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildByteSender, &sender);
  ASSERT_NE(node, nullptr) << talos_last_error();

  uint32_t size = 99;
  EXPECT_EQ(talos_sim_latest_bytes(sim_, "/relay/frames", nullptr, 0, &size),
            0);
  EXPECT_EQ(size, 0u);

  ASSERT_EQ(talos_sim_step(sim_, 25 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(sender.last_sent, 1);

  ASSERT_EQ(talos_sim_latest_bytes(sim_, "/relay/frames", nullptr, 0, &size),
            1);
  EXPECT_EQ(size, 3u);
  uint8_t out[4] = {};
  EXPECT_EQ(talos_sim_latest_bytes(sim_, "/relay/frames", out, 2, &size),
            TALOS_ERR);
  ASSERT_EQ(
      talos_sim_latest_bytes(sim_, "/relay/frames", out, sizeof out, &size), 1);
  EXPECT_EQ(size, 3u);
  EXPECT_EQ(out[0], 1u);
  EXPECT_EQ(out[1], 2u);
  EXPECT_EQ(out[2], 1u);  // tick 1 at 20 ms

  // Oversize returns 0 (dropped), empty payload is allowed.
  const uint8_t oversize[5] = {9, 9, 9, 9, 9};
  EXPECT_EQ(talos_byte_publisher_send(node, sender.out, oversize, 5), 0);
  EXPECT_EQ(talos_byte_publisher_send(node, sender.out, nullptr, 0), 1);
  ASSERT_EQ(
      talos_sim_latest_bytes(sim_, "/relay/frames", out, sizeof out, &size), 1);
  EXPECT_EQ(size, 0u);
  EXPECT_EQ(talos_byte_publisher_send(node, sender.out, nullptr, 1), TALOS_ERR);
}

// REQ-CONTRACT-14, REQ-RT-04, REQ-RT-06: invalid-index target, target-lane,
// and operator-arming lookups return errors without attaching Targets, and
// off-thread talos_target_source_name returns nullptr with the loop-thread
// error.
TEST_F(NodeApi, IndexedTargetLookupsValidateIndexAndLoopThread) {
  struct Probe {
    int32_t target_neg = TALOS_OK;
    int32_t target_zero = TALOS_OK;
    std::string target_zero_err;
    const char* source_neg = "";
    const char* source_zero = "";
    std::string source_zero_err;
    int32_t lane_neg = TALOS_OK;
    int32_t lane_zero = TALOS_OK;
    std::string lane_zero_err;
    int32_t arming_neg = TALOS_OK;
    int32_t arming_zero = TALOS_OK;
    std::string arming_zero_err;
  } probe;
  auto build_plain = [](TalosNode* node, void* user) -> int32_t {
    auto& p = *static_cast<Probe*>(user);
    float value = 0.0f;
    int32_t source = 99;
    p.target_neg = talos_target_get(node, -1, &value, &source);
    p.target_zero = talos_target_get(node, 0, &value, &source);
    p.target_zero_err = talos_last_error();
    p.source_neg = talos_target_source_name(node, -1, 0);
    p.source_zero = talos_target_source_name(node, 0, 0);
    p.source_zero_err = talos_last_error();
    p.lane_neg = talos_target_lane_send(node, -1, &value, sizeof value);
    p.lane_zero = talos_target_lane_send(node, 0, &value, sizeof value);
    p.lane_zero_err = talos_last_error();
    p.arming_neg = talos_operator_arming_armed(node, -1);
    p.arming_zero = talos_operator_arming_armed(node, 0);
    p.arming_zero_err = talos_last_error();
    return 0;
  };
  TalosNode* plain = talos_sim_add(sim_, "relay", build_plain, &probe);
  ASSERT_NE(plain, nullptr) << talos_last_error();

  EXPECT_EQ(probe.target_neg, TALOS_ERR);
  EXPECT_EQ(probe.target_zero, TALOS_ERR);
  EXPECT_NE(probe.target_zero_err.find("no target at index 0"),
            std::string::npos)
      << probe.target_zero_err;
  EXPECT_EQ(probe.source_neg, nullptr);
  EXPECT_EQ(probe.source_zero, nullptr);
  EXPECT_NE(probe.source_zero_err.find("no target at index 0"),
            std::string::npos)
      << probe.source_zero_err;
  EXPECT_EQ(probe.lane_neg, TALOS_ERR);
  EXPECT_EQ(probe.lane_zero, TALOS_ERR);
  EXPECT_NE(probe.lane_zero_err.find("no target lane at index 0"),
            std::string::npos)
      << probe.lane_zero_err;
  EXPECT_EQ(probe.arming_neg, TALOS_ERR);
  EXPECT_EQ(probe.arming_zero, TALOS_ERR);
  EXPECT_NE(probe.arming_zero_err.find("no operator arming at index 0"),
            std::string::npos)
      << probe.arming_zero_err;

  // Post-start invalid-index lookups on a node without Targets still report
  // out-of-range cleanly.
  float value = 0.0f;
  int32_t source = 99;
  EXPECT_EQ(talos_target_get(plain, 0, &value, &source), TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}.find("no target at index 0"),
            std::string::npos)
      << talos_last_error();
  EXPECT_EQ(talos_target_source_name(plain, 0, 0), nullptr);
  EXPECT_NE(std::string{talos_last_error()}.find("no target at index 0"),
            std::string::npos)
      << talos_last_error();
  EXPECT_EQ(talos_target_lane_send(plain, 0, &value, sizeof value), TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}.find("no target lane at index 0"),
            std::string::npos)
      << talos_last_error();
  EXPECT_EQ(talos_operator_arming_armed(plain, 0), TALOS_ERR);
  EXPECT_NE(
      std::string{talos_last_error()}.find("no operator arming at index 0"),
      std::string::npos)
      << talos_last_error();

  // Open a valid target on another node so off-thread rejection is exercised
  // both on an open target and on a node with no Targets attached.
  int64_t target = -1;
  auto build_target = [](TalosNode* node, void* user) -> int32_t {
    auto& idx = *static_cast<int64_t*>(user);
    idx = talos_target_open(node, sizeof(float), alignof(float), &kFloatSchema);
    return idx < 0 ? 1 : 0;
  };
  TalosNode* with_target = talos_sim_add(sim_, "roller", build_target, &target);
  ASSERT_NE(with_target, nullptr) << talos_last_error();
  ASSERT_NE(talos_target_source_name(with_target, target, 0), nullptr)
      << talos_last_error();

  const char* off_plain = "";
  std::string off_plain_err;
  const char* off_valid = "";
  std::string off_valid_err;
  std::thread worker{[&] {
    off_plain = talos_target_source_name(plain, 0, 0);
    off_plain_err = talos_last_error();
    off_valid = talos_target_source_name(with_target, target, 0);
    off_valid_err = talos_last_error();
  }};
  worker.join();
  EXPECT_EQ(off_plain, nullptr);
  EXPECT_NE(off_plain_err.find("loop thread"), std::string::npos)
      << off_plain_err;
  EXPECT_EQ(off_valid, nullptr);
  EXPECT_NE(off_valid_err.find("loop thread"), std::string::npos)
      << off_valid_err;
}

// --- Driver Station ------------------------------------------------------

int32_t BuildPilot(TalosNode* node, void* user) {
  auto count = [](void* packets) -> int32_t {
    ++*static_cast<int*>(packets);
    return 0;
  };
  return talos_driver_station(node, count, user);
}

TEST_F(NodeApi, DriverStationReadsWhatSimHardwareForwards) {
  int packets = 0;
  TalosNode* node = talos_sim_add(sim_, "relay", &BuildPilot, &packets);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();

  TalosDriverStationPacket packet{};
  packet.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_AUTONOMOUS;
  packet.alliance = 1;  // red
  packet.station = 2;
  packet.match_time_s = 7.5f;
  TalosJoystick& stick = packet.joysticks[0];
  stick.connected = 1;
  stick.axis_count = 2;
  stick.axes[0] = 0.25f;
  stick.axes[1] = -0.5f;
  stick.axes[2] = 0.75f;  // past axis_count
  stick.button_count = 3;
  stick.buttons = 0b101;
  stick.pov_count = 1;
  stick.povs[0] = 180;
  std::strncpy(stick.name, "pad", sizeof stick.name);
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &packet), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 25 * kMs), TALOS_OK) << talos_last_error();

  EXPECT_GT(packets, 0);
  TalosDriverStation ds{};
  ASSERT_EQ(talos_driver_station_read(node, &ds), TALOS_OK);
  EXPECT_EQ(ds.connected, 1);
  EXPECT_EQ(ds.enabled, 1);
  EXPECT_EQ(ds.autonomous, 1);
  EXPECT_EQ(ds.teleop, 0);
  EXPECT_EQ(ds.alliance, 1);
  EXPECT_EQ(ds.station, 2);
  EXPECT_DOUBLE_EQ(ds.match_time_s, 7.5);
  const TalosJoystick& read = ds.joysticks[0];
  EXPECT_EQ(read.connected, 1);
  EXPECT_EQ(read.axis_count, 2);
  EXPECT_FLOAT_EQ(read.axes[1], -0.5f);
  EXPECT_EQ(read.axes[2], 0.0f);  // as Joystick::axis reads it
  EXPECT_EQ(read.buttons, 0b101u);
  EXPECT_EQ(read.povs[0], 180);
  EXPECT_EQ(read.povs[1], -1);
  EXPECT_STREQ(read.name, "pad");
  EXPECT_EQ(ds.joysticks[1].connected, 0);

  EXPECT_EQ(talos_driver_station_read(node, nullptr), TALOS_ERR);
  talos_sim_hardware_destroy(hw);
}

struct Lanes {
  int64_t target = -1;
  int64_t lane = -1;
};

int32_t BuildLanes(TalosNode* node, void* user) {
  auto& l = *static_cast<Lanes*>(user);
  l.target =
      talos_target_open(node, sizeof(float), alignof(float), &kFloatSchema);
  // The roller writes its own subsystem's lane only in this test; the lint,
  // not the API, refuses that in a session.
  l.lane = talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                                  alignof(float), &kFloatSchema, -1);
  return l.target < 0 || l.lane < 0 ? 1 : 0;
}

TEST_F(NodeApi, TargetSelectsTheTeleopLaneAndLanesRelease) {
  Lanes lanes;
  TalosNode* node = talos_sim_add(sim_, "roller", &BuildLanes, &lanes);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  TalosDriverStationPacket packet{};
  packet.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_TELEOP;
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &packet), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();

  float out = 0;
  int32_t source = 7;
  EXPECT_EQ(talos_target_get(node, lanes.target, &out, &source), 0);
  EXPECT_EQ(source, -1);

  const float speed = 12.5f;
  ASSERT_EQ(talos_target_lane_send(node, lanes.lane, &speed, sizeof speed), 1);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_target_get(node, lanes.target, &out, &source), 1);
  EXPECT_FLOAT_EQ(out, 12.5f);
  EXPECT_STREQ(talos_target_source_name(node, lanes.target, source), "teleop");
  EXPECT_EQ(talos_target_get(node, lanes.target, nullptr, nullptr), 1);

  float latest = 0;
  int32_t active = -1;
  ASSERT_EQ(talos_sim_latest_target(sim_, "roller", "teleop", &latest,
                                    sizeof latest, alignof(float), &active),
            1);
  EXPECT_EQ(active, 1);
  EXPECT_FLOAT_EQ(latest, 12.5f);

  ASSERT_EQ(talos_target_lane_release(node, lanes.lane), 1);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_target_get(node, lanes.target, &out, &source), 0);

  // The harness writes the same envelope, stamped with the generation of the
  // Driver Station packet it forwarded last...
  const uint64_t generation = talos_sim_driver_station_generation(sim_);
  ASSERT_NE(generation, 0u);
  const float other = 3.0f;
  ASSERT_EQ(talos_sim_publish_target(sim_, "roller", "teleop", &other,
                                     sizeof other, alignof(float), nullptr),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_target_get(node, lanes.target, &out, &source), 1);
  EXPECT_FLOAT_EQ(out, 3.0f);
  // ... or with an explicit one: another generation never drives.
  const uint64_t earlier = generation - 1;
  ASSERT_EQ(talos_sim_publish_target(sim_, "roller", "teleop", &other,
                                     sizeof other, alignof(float), &earlier),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_target_get(node, lanes.target, &out, &source), 0);

  // Wrong sizes and alignments are refused, naming the problem.
  EXPECT_EQ(talos_target_lane_send(node, lanes.lane, &speed, 8), TALOS_ERR);
  EXPECT_EQ(talos_target_open(node, 12, 8, &kFloatSchema), -1);
  EXPECT_EQ(talos_target_source_name(node, lanes.target, 5), nullptr);

  // A silent Driver Station selects nothing.
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, nullptr), TALOS_OK);
  ASSERT_EQ(talos_target_lane_send(node, lanes.lane, &speed, sizeof speed), 1);
  ASSERT_EQ(talos_sim_step(sim_, 150 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_target_get(node, lanes.target, &out, &source), 0);
  talos_sim_hardware_destroy(hw);
}

// REQ-OPS-55: OperatorArming blocker C ABI round-trips kind/port/index, clears
// on arm, preserves 1-arg evaluate, and refuses unknown kind or bad handle.
TEST_F(NodeApi, OperatorArmingBlockerRoundTripsAndValidatesKind) {
  int64_t arming = -1;
  auto build = [](TalosNode* node, void* user) -> int32_t {
    *static_cast<int64_t*>(user) = talos_operator_arming_open(node);
    return *static_cast<int64_t*>(user) < 0 ? 1 : 0;
  };
  TalosNode* node = talos_sim_add(sim_, "roller", build, &arming);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  TalosDriverStationPacket packet{};
  packet.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_TELEOP;
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &packet), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();

  uint8_t kind = 99;
  int8_t port = 99;
  int16_t index = 99;
  ASSERT_EQ(talos_operator_arming_blocker(node, arming, &kind, &port, &index),
            TALOS_OK);
  EXPECT_EQ(kind, TALOS_ARMING_INPUT_NONE);
  EXPECT_EQ(port, -1);
  EXPECT_EQ(index, -1);

  // Legacy 1-arg evaluate(0) records OTHER/-1/-1.
  EXPECT_EQ(talos_operator_arming_evaluate(node, arming, 0), 0);
  ASSERT_EQ(talos_operator_arming_blocker(node, arming, &kind, &port, &index),
            TALOS_OK);
  EXPECT_EQ(kind, TALOS_ARMING_INPUT_OTHER);
  EXPECT_EQ(port, -1);
  EXPECT_EQ(index, -1);

  // Blocker overload records exact kind/port/index while disarmed.
  int32_t may_publish = -1;
  ASSERT_EQ(talos_operator_arming_evaluate_blocker(
                node, arming, 0, TALOS_ARMING_INPUT_AXIS, 1, 2, &may_publish),
            TALOS_OK);
  EXPECT_EQ(may_publish, 0);
  EXPECT_EQ(talos_operator_arming_armed(node, arming), 0);
  ASSERT_EQ(talos_operator_arming_blocker(node, arming, &kind, &port, &index),
            TALOS_OK);
  EXPECT_EQ(kind, TALOS_ARMING_INPUT_AXIS);
  EXPECT_EQ(port, 1);
  EXPECT_EQ(index, 2);

  // Neutral evaluation arms and clears blocker.
  ASSERT_EQ(talos_operator_arming_evaluate_blocker(
                node, arming, 1, TALOS_ARMING_INPUT_NONE, -1, -1, &may_publish),
            TALOS_OK);
  EXPECT_EQ(may_publish, 0);
  EXPECT_EQ(talos_operator_arming_armed(node, arming), 1);
  ASSERT_EQ(talos_operator_arming_blocker(node, arming, &kind, &port, &index),
            TALOS_OK);
  EXPECT_EQ(kind, TALOS_ARMING_INPUT_NONE);
  EXPECT_EQ(port, -1);
  EXPECT_EQ(index, -1);

  // While armed, non-neutral returns 1 and keeps blocker cleared.
  ASSERT_EQ(talos_operator_arming_evaluate_blocker(
                node, arming, 0, TALOS_ARMING_INPUT_BUTTON, 0, 4, &may_publish),
            TALOS_OK);
  EXPECT_EQ(may_publish, 1);
  ASSERT_EQ(talos_operator_arming_blocker(node, arming, &kind, &port, &index),
            TALOS_OK);
  EXPECT_EQ(kind, TALOS_ARMING_INPUT_NONE);
  EXPECT_EQ(port, -1);
  EXPECT_EQ(index, -1);

  // Invalid kind and invalid handle are refused.
  EXPECT_EQ(talos_operator_arming_evaluate_blocker(node, arming, 0, 99, 0, 0,
                                                   &may_publish),
            TALOS_ERR);
  EXPECT_EQ(talos_operator_arming_blocker(node, -1, &kind, &port, &index),
            TALOS_ERR);
  talos_sim_hardware_destroy(hw);
}

// REQ-SAFE-14, REQ-CONTRACT-14: C ABI enforces OperatorArming when a node
// reading DriverStation opens a teleop-policy target lane, both at startup
// (talos_sim_add) and on lazy talos_driver_station_read in update().
TEST_F(NodeApi, OperatorProducerTeleopLaneRequiresOperatorArming) {
  {
    SCOPED_TRACE("talos_driver_station + unarmed teleop lane fails sim_add");
    auto build = [](TalosNode* node, void*) -> int32_t {
      if (talos_driver_station(node, nullptr, nullptr) != TALOS_OK) return 1;
      if (talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                                 alignof(float), &kFloatSchema, -1) < 0) {
        return 1;
      }
      return 0;
    };
    EXPECT_EQ(talos_sim_add(sim_, "driver", build, nullptr), nullptr);
    const std::string err = talos_last_error();
    EXPECT_NE(err.find("OperatorArming"), std::string::npos) << err;
    EXPECT_NE(err.find("REQ-SAFE-14"), std::string::npos) << err;
    EXPECT_NE(err.find("/roller/target/teleop"), std::string::npos) << err;
  }

  {
    SCOPED_TRACE("lazy talos_driver_station_read in update returns TALOS_ERR");
    struct LazyState {
      TalosNode* node = nullptr;
      int attempts = 0;
      int failures = 0;
      std::string last_err;
    } state;
    auto update = [](void* user) -> int32_t {
      auto& s = *static_cast<LazyState*>(user);
      for (int i = 0; i < 2; ++i) {
        ++s.attempts;
        TalosDriverStation ds{};
        if (talos_driver_station_read(s.node, &ds) == TALOS_ERR) {
          ++s.failures;
          s.last_err = talos_last_error();
        }
      }
      return 0;
    };
    TalosSim* sim2 = talos_sim_from_toml(kRobotToml);
    ASSERT_NE(sim2, nullptr) << talos_last_error();
    struct LazyBundle {
      LazyState* state;
      TalosCallback update_fn;
    } bundle{&state, update};
    auto build_with_update = [](TalosNode* n, void* user) -> int32_t {
      auto& b = *static_cast<LazyBundle*>(user);
      b.state->node = n;
      if (talos_target_lane_open(n, "roller", "teleop", sizeof(float),
                                 alignof(float), &kFloatSchema, -1) < 0) {
        return 1;
      }
      return talos_node_set_update(n, b.update_fn, b.state);
    };
    ASSERT_NE(talos_sim_add(sim2, "lazy_driver", build_with_update, &bundle),
              nullptr)
        << talos_last_error();
    ASSERT_EQ(talos_sim_step(sim2, 20 * kMs), TALOS_OK) << talos_last_error();
    EXPECT_GE(state.attempts, 2);
    EXPECT_EQ(state.failures, state.attempts);
    EXPECT_NE(state.last_err.find("OperatorArming"), std::string::npos)
        << state.last_err;
    talos_sim_destroy(sim2);
  }

  {
    SCOPED_TRACE("armed teleop lane and autonomous lane succeed");
    auto build_armed = [](TalosNode* node, void*) -> int32_t {
      if (talos_driver_station(node, nullptr, nullptr) != TALOS_OK) return 1;
      const int64_t arming = talos_operator_arming_open(node);
      if (arming < 0) return 1;
      if (talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                                 alignof(float), &kFloatSchema, arming) < 0) {
        return 1;
      }
      if (talos_target_lane_open(node, "roller", "auto", sizeof(float),
                                 alignof(float), &kFloatSchema, -1) < 0) {
        return 1;
      }
      return 0;
    };
    EXPECT_NE(talos_sim_add(sim_, "armed_driver", build_armed, nullptr),
              nullptr)
        << talos_last_error();
  }
}

}  // namespace
