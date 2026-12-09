// The target-lanes and operator-arming section of node_api.h: talos::Target,
// talos::TargetLane and talos::OperatorArming.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>

#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/node/node.h"
#include "talOS/node_api/internal.h"
#include "talOS/node_api/node_api.h"

namespace talos::node_api {
namespace {

talos::ArmingInputKind ArmingInputKindOf(std::uint8_t kind) {
  if (kind > TALOS_ARMING_INPUT_OTHER) {
    throw std::invalid_argument("unknown arming input kind " +
                                std::to_string(kind));
  }
  return static_cast<talos::ArmingInputKind>(kind);
}

constexpr bool SameArmingKind(std::uint8_t abi, talos::ArmingInputKind kind) {
  return abi == static_cast<std::uint8_t>(kind);
}
static_assert(
    SameArmingKind(TALOS_ARMING_INPUT_NONE, talos::ArmingInputKind::kNone) &&
    SameArmingKind(TALOS_ARMING_INPUT_AXIS, talos::ArmingInputKind::kAxis) &&
    SameArmingKind(TALOS_ARMING_INPUT_BUTTON,
                   talos::ArmingInputKind::kButton) &&
    SameArmingKind(TALOS_ARMING_INPUT_POV, talos::ArmingInputKind::kPov) &&
    SameArmingKind(TALOS_ARMING_INPUT_OTHER, talos::ArmingInputKind::kOther));

}  // namespace
}  // namespace talos::node_api

using namespace talos::node_api;
using talos::detail::TargetAccess;

extern "C" {

int64_t talos_target_open(TalosNode* node, uint32_t message_bytes,
                          uint32_t alignment, const TalosSchema* schema) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(TargetAccess::open_target(
        AsNode(node), message_bytes, alignment, Schema(schema)));
  });
}

int32_t talos_target_get(TalosNode* node, int64_t target, void* out,
                         int32_t* source_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    talos::Node& n = AsNode(node);
    std::int32_t source = -1;
    const void* message = TargetAccess::target_get(n, Index(target), source);
    if (source_index != nullptr) *source_index = source;
    if (message == nullptr) return 0;
    if (out != nullptr) {
      std::memcpy(out, message, TargetAccess::target_bytes(n, Index(target)));
    }
    return 1;
  });
}

const char* talos_target_source_name(TalosNode* node, int64_t target,
                                     int32_t source_index) {
  return Guard<const char*>(nullptr, [&] {
    const auto sources =
        TargetAccess::target_sources(AsNode(node), Index(target));
    if (source_index < 0 ||
        static_cast<std::size_t>(source_index) >= sources.size()) {
      throw std::out_of_range("no target source " +
                              std::to_string(source_index));
    }
    return sources[static_cast<std::size_t>(source_index)].c_str();
  });
}

int64_t talos_target_lane_open(TalosNode* node, const char* subsystem,
                               const char* source, uint32_t message_bytes,
                               uint32_t alignment, const TalosSchema* schema,
                               int64_t arming) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(TargetAccess::open_lane(
        AsNode(node), NonNull(subsystem, "subsystem"),
        NonNull(source, "source"), message_bytes, alignment, Schema(schema),
        arming < 0 ? std::nullopt : std::optional{Index(arming)}));
  });
}

int32_t talos_target_lane_send(TalosNode* node, int64_t lane,
                               const void* message, uint32_t size) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return TargetAccess::lane_send(AsNode(node), Index(lane), message, size)
               ? 1
               : 0;
  });
}

int32_t talos_target_lane_release(TalosNode* node, int64_t lane) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return TargetAccess::lane_release(AsNode(node), Index(lane)) ? 1 : 0;
  });
}

int64_t talos_operator_arming_open(TalosNode* node) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(TargetAccess::open_arming(AsNode(node)));
  });
}

int32_t talos_operator_arming_evaluate(TalosNode* node, int64_t arming,
                                       int32_t neutral) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return TargetAccess::arming_evaluate(AsNode(node), Index(arming),
                                         neutral != 0)
               ? 1
               : 0;
  });
}

int32_t talos_operator_arming_evaluate_blocker(TalosNode* node, int64_t handle,
                                               int32_t inputs_neutral,
                                               uint8_t kind, int8_t port,
                                               int16_t index,
                                               int32_t* out_armed) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const talos::ArmingBlocker blocker{ArmingInputKindOf(kind), port, index};
    const bool armed = TargetAccess::arming_evaluate(
        AsNode(node), Index(handle), inputs_neutral != 0, blocker);
    if (out_armed != nullptr) *out_armed = armed ? 1 : 0;
    return TALOS_OK;
  });
}

int32_t talos_operator_arming_armed(TalosNode* node, int64_t arming) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return TargetAccess::arming_armed(AsNode(node), Index(arming)) ? 1 : 0;
  });
}

int32_t talos_operator_arming_blocker(TalosNode* node, int64_t handle,
                                      uint8_t* out_kind, int8_t* out_port,
                                      int16_t* out_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    const talos::ArmingBlocker blocker =
        TargetAccess::arming_blocker(AsNode(node), Index(handle));
    if (out_kind != nullptr) *out_kind = static_cast<uint8_t>(blocker.kind);
    if (out_port != nullptr) *out_port = blocker.port;
    if (out_index != nullptr) *out_index = blocker.index;
    return TALOS_OK;
  });
}

int32_t talos_operator_arming_disarm(TalosNode* node, int64_t arming) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    TargetAccess::arming_disarm(AsNode(node), Index(arming));
    return TALOS_OK;
  });
}

}  // extern "C"
