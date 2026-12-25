#include "talOS/telemetry/node.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "flatbuffers/reflection.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/identity.h"
#include "talOS/telemetry/config_validation.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace talos::telemetry {
namespace {

constexpr std::int64_t kDefaultStaleTimeoutUs = 100'000;
constexpr std::size_t kInitialBuilderBytes = 2048;
constexpr std::uint64_t kDictionaryResendIntervalTicks = 100;
// Distinct non-zero sentinels ensure FlatBufferBuilder allocates table slots
// for all three header scalars when building cached dictionary page templates
// and verify each discovered byte offset matches its expected field.
constexpr std::uint64_t kCacheStreamSentinel = 0x1122334455667788ull;
constexpr std::uint64_t kCacheSequenceSentinel = 0x2233445566778899ull;
constexpr std::uint64_t kCacheTimestampSentinel = 0x33445566778899AAull;

std::optional<std::size_t> FindRootScalarU64Offset(
    std::span<const std::uint8_t> buf, flatbuffers::voffset_t vtable_field,
    std::uint64_t expected_sentinel) {
  constexpr std::size_t kPrefixBytes = sizeof(flatbuffers::uoffset_t);
  if (buf.size() < kPrefixBytes + sizeof(flatbuffers::uoffset_t)) {
    return std::nullopt;
  }
  const auto root_rel = flatbuffers::ReadScalar<flatbuffers::uoffset_t>(
      buf.data() + kPrefixBytes);
  if (root_rel > buf.size() - kPrefixBytes) return std::nullopt;
  const std::size_t table_pos = kPrefixBytes + root_rel;
  if (sizeof(flatbuffers::soffset_t) > buf.size() - table_pos) {
    return std::nullopt;
  }
  const auto vtable_rel =
      flatbuffers::ReadScalar<flatbuffers::soffset_t>(buf.data() + table_pos);
  const std::int64_t vtable_pos_signed =
      static_cast<std::int64_t>(table_pos) - vtable_rel;
  if (vtable_pos_signed < static_cast<std::int64_t>(kPrefixBytes)) {
    return std::nullopt;
  }
  const auto vtable_pos = static_cast<std::size_t>(vtable_pos_signed);
  if (vtable_pos > buf.size() ||
      sizeof(flatbuffers::voffset_t) > buf.size() - vtable_pos) {
    return std::nullopt;
  }
  const auto vtable_size =
      flatbuffers::ReadScalar<flatbuffers::voffset_t>(buf.data() + vtable_pos);
  if (vtable_field >= vtable_size ||
      vtable_field > buf.size() - vtable_pos - sizeof(flatbuffers::voffset_t)) {
    return std::nullopt;
  }
  const auto field_rel = flatbuffers::ReadScalar<flatbuffers::voffset_t>(
      buf.data() + vtable_pos + vtable_field);
  if (field_rel == 0 || field_rel > buf.size() - table_pos) {
    return std::nullopt;
  }
  const std::size_t field_pos = table_pos + field_rel;
  if (sizeof(std::uint64_t) > buf.size() - field_pos) return std::nullopt;
  if (flatbuffers::ReadScalar<std::uint64_t>(buf.data() + field_pos) !=
      expected_sentinel) {
    return std::nullopt;
  }
  return field_pos;
}

// How long a topic whose writer stopped is still carried: at least 1 us,
// since at zero or less no topic is ever fresh and the node publishes
// nothing, and at most kMaxStaleTimeoutUs, so a stopped writer's last value
// is not shown as current for longer than any node may act on one
// (REQ-OPS-22).
Duration ReadStaleTimeout(Node& node) {
  const auto us =
      node.param<std::int64_t>("stale_timeout_us", kDefaultStaleTimeoutUs);
  if (us < 1 || us > kMaxStaleTimeoutUs) {
    throw std::invalid_argument(
        "telemetry: stale_timeout_us = " + std::to_string(us) +
        " is outside [1, " + std::to_string(kMaxStaleTimeoutUs) +
        "]: a topic older than it is absent, so at zero or less nothing "
        "is published and past the bound a stopped writer's last value "
        "is shown as current");
  }
  return std::chrono::microseconds{us};
}

// Every [[subsystem.labels]] entry, its `from` read with param_of via
// ParseLabelSpecs (config_validation.h), recording parameter reads for
// --describe / LintParameterKeys.
std::vector<LabelSpec> ReadLabels(Node& node) {
  using talos::detail::NodeAccess;
  return ParseLabelSpecs(
      NodeAccess::robot_config(node), node.name(),
      LabelParamHooks{
          .on_own_string =
              [&node](std::string_view key) {
                static_cast<void>(node.param<std::string>(key, ""));
              },
          .on_own_string_list =
              [&node](std::string_view key) {
                static_cast<void>(
                    node.param<std::vector<std::string>>(key, {}));
              },
          .on_from_string_list =
              [&node](std::string_view subsystem, std::string_view key) {
                static_cast<void>(
                    node.param_of<std::vector<std::string>>(subsystem, key));
              },
      });
}

// Pages the dictionary once, which throws, naming the channel, when one
// channel's entry cannot fit a dictionary page alone, and refuses a
// dictionary-resend tick that would exceed the `/talos/telemetry` ring. For
// a graph-built dictionary (the launcher's --describe-only and every launch)
// it formats the pages a tick takes, so a config author sees the cost of a
// channel.
std::string FormatPageBudget(const std::vector<ChannelDef>& dictionary,
                             bool report) {
  const PageBudget budget = CheckDictionaryPageBudget(dictionary);
  if (!report) return {};
  std::ostringstream out;
  out << "telemetry: " << dictionary.size() << " channels; "
      << budget.value_pages << " value page(s) per tick, " << budget.value_bytes
      << " B worst case (largest " << budget.largest_value_page << " of "
      << telemetry_wire::kMaxValueFrameBytes << " B); dictionary "
      << budget.dictionary_pages << " page(s), " << budget.dictionary_bytes
      << " B\n";
  return out.str();
}

}  // namespace

struct Telemetry::Impl {
  // A dictionary channel and the scalar it reads (channels.h).
  struct FieldReader {
    std::size_t channel_index;
    Channel channel;
  };

  struct ObservedTopic {
    std::string name;
    std::size_t sub_index{0};
    std::size_t message_bytes{0};
    std::vector<FieldReader> readers;
    bool is_driver_station{false};
    // Each DriverStationChannels() channel's dictionary index, in order.
    std::array<std::size_t, kDriverStationChannelCount> ds_channels{};
  };

  Impl(Node& node_ref, Duration stale, std::vector<std::string> include_globs,
       std::vector<std::string> exclude_globs, const std::string& topic,
       std::string pose_topic)
      : node{node_ref},
        stale_after{stale},
        include_globs_{std::move(include_globs)},
        exclude_globs_{std::move(exclude_globs)},
        pose_topic_{std::move(pose_topic)},
        studio{node.publish_bytes(topic, telemetry_wire::slot_bytes,
                                  kTopicOptions)} {}

  // Carries channel `index` this tick; an excluded channel (index past the
  // dictionary) carries nothing.
  void SetRaw(std::size_t index, std::uint64_t raw) {
    if (index >= dictionary.size()) return;
    tick_channels.push_back(static_cast<std::uint32_t>(index));
    tick_values.push_back(raw);
  }

  void SetBool(std::size_t index, bool value) { SetRaw(index, value ? 1 : 0); }

  std::size_t AddChannel(std::string name, ChannelKind kind,
                         std::string unit = "",
                         std::vector<std::string> labels = {},
                         AlertLevel alert = Talos::Telemetry::AlertLevel_None) {
    return AppendValidatedChannel(dictionary, exclude_globs_, std::move(name),
                                  kind, std::move(unit), std::move(labels),
                                  alert);
  }

  void BuildFromGraph(const introspect::DeclaredGraph& graph,
                      std::map<std::string, std::size_t>& uncounted) {
    // Check if pose_topic_ is defined in graph
    if (!pose_topic_.empty()) {
      bool found_pose_topic = false;
      for (const auto& node_desc : graph) {
        for (const auto& source : node_desc.sources) {
          if (source.name == pose_topic_ &&
              source.kind == event::SourceKind::SENDER) {
            found_pose_topic = true;
            SetupPoseExtraction(source);
            break;
          }
        }
        if (has_pose) break;
      }
      if (!found_pose_topic) {
        throw std::invalid_argument("telemetry: pose topic '" + pose_topic_ +
                                    "' is absent from graph");
      }
      if (!has_pose) {
        throw std::invalid_argument("telemetry: pose topic '" + pose_topic_ +
                                    "' has no geometry.Pose2d field");
      }
    }

    ForEachTelemetryTopic(
        graph, include_globs_, exclude_globs_,
        [this, &uncounted](const introspect::naming::SourceShape& source) {
          if (source.name == kDriverStationTopic) {
            ObserveDriverStation(source);
          } else {
            ObserveDescribedTopic(source, uncounted);
          }
        });
  }

  void SetupPoseExtraction(const introspect::naming::SourceShape& source) {
    using talos::detail::NodeAccess;

    if (source.bfbs.empty()) {
      throw std::invalid_argument("telemetry: pose topic '" + source.name +
                                  "' has no schema");
    }

    const reflection::Schema* schema = schema::VerifySchema(source.bfbs);
    if (schema == nullptr) {
      throw std::invalid_argument(
          "telemetry: failed to verify schema for pose topic '" + source.name +
          "'");
    }
    const reflection::Object* object =
        schema->objects() != nullptr
            ? schema->objects()->LookupByKey(source.schema.c_str())
            : nullptr;
    if (!object || !object->is_struct() || object->fields() == nullptr) {
      throw std::invalid_argument("telemetry: schema object '" + source.schema +
                                  "' for pose topic '" + source.name +
                                  "' is missing or not a struct");
    }

    auto read_double_offset =
        [&](const reflection::Field& sub_field, std::size_t base_offset,
            std::string_view prefix, std::size_t& out) -> void {
      const std::string field_name =
          sub_field.name() != nullptr ? sub_field.name()->str() : "";
      if (sub_field.type() == nullptr ||
          sub_field.type()->base_type() != reflection::BaseType::Double) {
        throw std::invalid_argument("telemetry: pose topic '" + source.name +
                                    "' " + std::string{prefix} + field_name +
                                    " must be a double");
      }
      const std::size_t offset = base_offset + sub_field.offset();
      if (offset > source.message_bytes ||
          sizeof(double) > source.message_bytes - offset) {
        throw std::invalid_argument("telemetry: pose topic '" + source.name +
                                    "' " + std::string{prefix} + field_name +
                                    " exceeds message_bytes");
      }
      out = offset;
    };

    bool found_pose = false;
    std::size_t x_offset = 0;
    std::size_t y_offset = 0;
    std::size_t yaw_offset = 0;
    for (const auto* field : *object->fields()) {
      if (field == nullptr || field->type() == nullptr) continue;
      const auto& type = *field->type();
      if (type.base_type() == reflection::BaseType::Obj && type.index() >= 0 &&
          static_cast<std::size_t>(type.index()) < schema->objects()->size()) {
        const auto* sub_obj = schema->objects()->Get(
            static_cast<flatbuffers::uoffset_t>(type.index()));
        if (sub_obj != nullptr && sub_obj->is_struct() &&
            sub_obj->fields() != nullptr && sub_obj->name() != nullptr &&
            sub_obj->name()->string_view() == "geometry.Pose2d") {
          const std::size_t pose_offset = field->offset();
          bool found_x = false;
          bool found_y = false;
          bool found_yaw = false;
          for (const auto* sub_field : *sub_obj->fields()) {
            if (sub_field == nullptr || sub_field->name() == nullptr) continue;
            const std::string_view sub_name = sub_field->name()->string_view();
            if (sub_name == "x_m") {
              read_double_offset(*sub_field, pose_offset, "geometry.Pose2d.",
                                 x_offset);
              found_x = true;
            } else if (sub_name == "y_m") {
              read_double_offset(*sub_field, pose_offset, "geometry.Pose2d.",
                                 y_offset);
              found_y = true;
            } else if (sub_name == "yaw_rad") {
              read_double_offset(*sub_field, pose_offset, "geometry.Pose2d.",
                                 yaw_offset);
              found_yaw = true;
            }
          }
          if (found_x && found_y && found_yaw) {
            found_pose = true;
            break;
          }
        }
      }
    }

    if (!found_pose) {
      const reflection::Field* flat_x = nullptr;
      const reflection::Field* flat_y = nullptr;
      const reflection::Field* flat_yaw = nullptr;
      for (const auto* field : *object->fields()) {
        if (field == nullptr || field->name() == nullptr) continue;
        const std::string_view name = field->name()->string_view();
        if (name == "x_m") flat_x = field;
        if (name == "y_m") flat_y = field;
        if (name == "yaw_rad") flat_yaw = field;
      }
      if (flat_x != nullptr && flat_y != nullptr && flat_yaw != nullptr) {
        read_double_offset(*flat_x, 0, "", x_offset);
        read_double_offset(*flat_y, 0, "", y_offset);
        read_double_offset(*flat_yaw, 0, "", yaw_offset);
        found_pose = true;
      }
    }

    if (!found_pose) {
      throw std::invalid_argument(
          "telemetry: pose topic '" + source.name +
          "' has no geometry.Pose2d or top-level (x_m, y_m, yaw_rad) fields");
    }

    bool has_z = false;
    std::size_t z_offset = 0;
    bool has_roll = false;
    std::size_t roll_offset = 0;
    bool has_pitch = false;
    std::size_t pitch_offset = 0;
    bool has_valid_field = false;
    std::size_t valid_offset = 0;
    for (const auto* field : *object->fields()) {
      if (field == nullptr || field->type() == nullptr ||
          field->name() == nullptr) {
        continue;
      }
      const std::string_view field_name = field->name()->string_view();
      if (field_name == "z_m") {
        read_double_offset(*field, 0, "", z_offset);
        has_z = true;
      } else if (field_name == "roll_rad") {
        read_double_offset(*field, 0, "", roll_offset);
        has_roll = true;
      } else if (field_name == "pitch_rad") {
        read_double_offset(*field, 0, "", pitch_offset);
        has_pitch = true;
      } else if (field_name == "valid" &&
                 field->type()->base_type() == reflection::BaseType::Bool) {
        const std::size_t offset = field->offset();
        if (offset > source.message_bytes ||
            sizeof(bool) > source.message_bytes - offset) {
          throw std::invalid_argument("telemetry: pose topic '" + source.name +
                                      "' valid field exceeds message_bytes");
        }
        has_valid_field = true;
        valid_offset = offset;
      }
    }

    pose_sub_index = NodeAccess::add_observer(
        node, source.name, source.message_bytes, source.alignment,
        {source.schema, source.schema_hash, source.bfbs});
    pose_x_offset = x_offset;
    pose_y_offset = y_offset;
    pose_has_z = has_z;
    pose_z_offset = z_offset;
    pose_has_roll = has_roll;
    pose_roll_offset = roll_offset;
    pose_has_pitch = has_pitch;
    pose_pitch_offset = pitch_offset;
    pose_yaw_offset = yaw_offset;
    pose_has_valid_field = has_valid_field;
    pose_valid_offset = valid_offset;
    has_pose = true;
  }

  void ObserveDriverStation(const introspect::naming::SourceShape& source) {
    using talos::detail::NodeAccess;

    const std::size_t sub_idx = NodeAccess::add_observer(
        node, source.name, source.message_bytes, source.alignment,
        {source.schema, source.schema_hash, source.bfbs});

    ObservedTopic topic;
    topic.name = source.name;
    topic.sub_index = sub_idx;
    topic.message_bytes = source.message_bytes;
    topic.is_driver_station = true;

    const std::vector<Channel> channels = DriverStationChannels();
    for (std::size_t i = 0; i < channels.size() && i < topic.ds_channels.size();
         ++i) {
      topic.ds_channels[i] = AddChannel(channels[i].name, channels[i].kind,
                                        channels[i].unit, channels[i].labels);
    }

    observed_topics.push_back(std::move(topic));
  }

  void ObserveDescribedTopic(const introspect::naming::SourceShape& source,
                             std::map<std::string, std::size_t>& uncounted) {
    using talos::detail::NodeAccess;

    // Excluded channels are not flattened or counted. Past one more than a
    // dictionary holds, the rest are counted, not built, and CheckChannelCap
    // refuses the dictionary naming the topic with every channel it keeps,
    // as for any source too large to serve whole.
    FlattenOptions options;
    options.keep = [this](std::string_view name) {
      return !MatchesAnyGlob(name, exclude_globs_);
    };
    options.max_channels = telemetry_wire::kMaxChannels + 1;
    options.truncate = true;
    std::size_t kept = 0;
    std::vector<Channel> channels =
        FlattenTopic(source.name, source.schema, source.bfbs, options, &kept);
    if (kept > channels.size()) {
      uncounted[ChannelSourceBucket(source.name)] += kept - channels.size();
    }

    std::size_t sub_idx = 0;
    if (has_pose && source.name == pose_topic_) {
      sub_idx = pose_sub_index;
    } else {
      sub_idx = NodeAccess::add_observer(
          node, source.name, source.message_bytes, source.alignment,
          {source.schema, source.schema_hash, source.bfbs});
    }

    ObservedTopic topic;
    topic.name = source.name;
    topic.sub_index = sub_idx;
    topic.message_bytes = source.message_bytes;
    for (Channel& channel : channels) {
      const std::size_t index =
          AddChannel(channel.name, channel.kind, channel.unit, channel.labels,
                     channel.alert);
      if (index == std::numeric_limits<std::size_t>::max()) continue;
      topic.readers.push_back(FieldReader{index, std::move(channel)});
    }

    observed_topics.push_back(std::move(topic));
  }

  // Pre-encoded immutable dictionary page and byte offsets of the three
  // per-tick header scalars patched in place on each resend.
  struct CachedDictionaryPage {
    std::vector<std::uint8_t> bytes;
    std::size_t stream_id_offset{0};
    std::size_t sequence_id_offset{0};
    std::size_t timestamp_ns_offset{0};
  };

  void CacheDictionaryPages() {
    cached_dictionary_pages.clear();
    const PageHeader template_header{
        .stream_id = kCacheStreamSentinel,
        .sequence_id = kCacheSequenceSentinel,
        .timestamp_ns = kCacheTimestampSentinel,
        .dictionary_id = dictionary_id,
        .channel_count = static_cast<std::uint32_t>(dictionary.size())};
    bool ok = true;
    EncodeDictionaryPages(
        builder, dictionary_scratch, template_header, dictionary,
        [&](std::span<const std::uint8_t> page) {
          if (!ok) return;
          const auto stream_off = FindRootScalarU64Offset(
              page, Talos::Telemetry::Frame::VT_STREAM_ID,
              kCacheStreamSentinel);
          const auto seq_off = FindRootScalarU64Offset(
              page, Talos::Telemetry::Frame::VT_SEQUENCE_ID,
              kCacheSequenceSentinel);
          const auto ts_off = FindRootScalarU64Offset(
              page, Talos::Telemetry::Frame::VT_TIMESTAMP_NS,
              kCacheTimestampSentinel);
          if (!stream_off || !seq_off || !ts_off) {
            ok = false;
            return;
          }
          CachedDictionaryPage cached;
          cached.bytes.assign(page.begin(), page.end());
          cached.stream_id_offset = *stream_off;
          cached.sequence_id_offset = *seq_off;
          cached.timestamp_ns_offset = *ts_off;
          cached_dictionary_pages.push_back(std::move(cached));
        });
    if (!ok) cached_dictionary_pages.clear();
  }

  Node& node;
  Duration stale_after;
  std::vector<std::string> include_globs_;
  std::vector<std::string> exclude_globs_;
  std::string pose_topic_;
  BytePublisher studio;

  std::vector<ChannelDef> dictionary;
  std::uint32_t dictionary_id{0};
  std::vector<CachedDictionaryPage> cached_dictionary_pages;
  // This tick's carried channels and their raw samples, index-aligned.
  std::vector<std::uint32_t> tick_channels;
  std::vector<std::uint64_t> tick_values;
  flatbuffers::FlatBufferBuilder builder{kInitialBuilderBytes};
  DictionaryScratch dictionary_scratch;
  std::uint64_t sequence{0};
  bool last_frame_had_fresh{false};

  std::size_t idx_pose_valid{0};
  bool has_pose{false};
  std::size_t pose_sub_index{0};
  std::size_t pose_x_offset{0};
  std::size_t pose_y_offset{0};
  bool pose_has_z{false};
  std::size_t pose_z_offset{0};
  bool pose_has_roll{false};
  std::size_t pose_roll_offset{0};
  bool pose_has_pitch{false};
  std::size_t pose_pitch_offset{0};
  std::size_t pose_yaw_offset{0};
  bool pose_has_valid_field{false};
  std::size_t pose_valid_offset{0};

  std::vector<ObservedTopic> observed_topics;
};

Telemetry::Telemetry(Node& node) {
  using talos::detail::NodeAccess;

  const Duration stale_after = ReadStaleTimeout(node);
  std::vector<std::string> include_globs = node.param<std::vector<std::string>>(
      "include", std::vector<std::string>{"*"});
  std::vector<std::string> exclude_globs = node.param<std::vector<std::string>>(
      "exclude", std::vector<std::string>{});
  std::vector<LabelSpec> labels = ReadLabels(node);
  const auto& studio_cfg = NodeAccess::robot_config(node).studio;
  impl_ = std::make_unique<Impl>(node, stale_after, std::move(include_globs),
                                 std::move(exclude_globs), studio_cfg.topic,
                                 studio_cfg.pose_topic);

  impl_->idx_pose_valid =
      impl_->AddChannel("pose/valid", Talos::Telemetry::ChannelKind_Bool);

  // Per topic (without its leading slash), channels kept past the cap and
  // so not built: they count in CheckDictionaryChannelCap's refusal.
  std::map<std::string, std::size_t> uncounted;
  const introspect::DeclaredGraph* graph = NodeAccess::declared_graph(node);
  if (graph != nullptr) {
    impl_->BuildFromGraph(*graph, uncounted);
    // The first --describe probe has no graph, so no channels to label;
    // ReadLabels has checked every `from` already.
    ApplyLabelSpecs(labels, impl_->dictionary);
  }

  // Studio's bridge sends a client an update only whole, so the largest one,
  // a keyframe of every channel, must fit its burst: refuse a dictionary past
  // kMaxChannels, naming the topics with the most channels to exclude.
  CheckDictionaryChannelCap(impl_->dictionary, uncounted);
  // The driver dashboard's layout ([studio] dashboard): the first
  // --describe probe has no dictionary, so it checks only what the file
  // alone decides.
  const std::string& dashboard = studio_cfg.dashboard;
  if (!dashboard.empty()) {
    const DashboardLayout layout = ParseDashboardLayout(dashboard);
    if (graph != nullptr) {
      CheckDashboardAgainstDictionary(layout, impl_->dictionary);
    }
  }
  impl_->dictionary_id = DictionaryId(impl_->dictionary);
  stream_id_ = RandomStreamId();
  // update() fills these without reallocating.
  impl_->tick_channels.reserve(impl_->dictionary.size());
  impl_->tick_values.reserve(impl_->dictionary.size());
  impl_->dictionary_scratch.entries.reserve(impl_->dictionary.size());
  impl_->dictionary_scratch.labels.reserve(telemetry_wire::kMaxEnumLabels);

  ReportPages(FormatPageBudget(impl_->dictionary, graph != nullptr));
  impl_->CacheDictionaryPages();
}

Telemetry::~Telemetry() = default;
Telemetry::Telemetry(Telemetry&&) noexcept = default;
Telemetry& Telemetry::operator=(Telemetry&&) noexcept = default;

std::uint32_t Telemetry::dictionary_id() const { return impl_->dictionary_id; }

const std::vector<ChannelDef>& Telemetry::dictionary() const {
  return impl_->dictionary;
}

void Telemetry::update() {
  using talos::detail::NodeAccess;

  Impl& s = *impl_;
  bool pose_ok = false;
  Talos::Telemetry::Pose chassis{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  if (s.has_pose) {
    const bool fresh =
        NodeAccess::subscription_fresh(s.node, s.pose_sub_index, s.stale_after);
    if (fresh) {
      const auto* raw = static_cast<const std::uint8_t*>(
          NodeAccess::subscription_value(s.node, s.pose_sub_index));
      bool valid = true;
      if (s.pose_has_valid_field) {
        valid = *(raw + s.pose_valid_offset) != 0;
      }
      double x_m = 0.0;
      double y_m = 0.0;
      double z_m = 0.0;
      double roll_rad = 0.0;
      double pitch_rad = 0.0;
      double yaw_rad = 0.0;
      std::memcpy(&x_m, raw + s.pose_x_offset, sizeof(double));
      std::memcpy(&y_m, raw + s.pose_y_offset, sizeof(double));
      if (s.pose_has_z) {
        std::memcpy(&z_m, raw + s.pose_z_offset, sizeof(double));
      }
      if (s.pose_has_roll) {
        std::memcpy(&roll_rad, raw + s.pose_roll_offset, sizeof(double));
      }
      if (s.pose_has_pitch) {
        std::memcpy(&pitch_rad, raw + s.pose_pitch_offset, sizeof(double));
      }
      std::memcpy(&yaw_rad, raw + s.pose_yaw_offset, sizeof(double));
      if (valid && std::isfinite(x_m) && std::isfinite(y_m) &&
          std::isfinite(z_m) && std::isfinite(roll_rad) &&
          std::isfinite(pitch_rad) && std::isfinite(yaw_rad)) {
        pose_ok = true;
        chassis = {x_m, y_m, z_m, roll_rad, pitch_rad, yaw_rad};
      }
    }
  }

  bool any_source_fresh = pose_ok;
  for (const auto& topic : s.observed_topics) {
    if (NodeAccess::subscription_fresh(s.node, topic.sub_index,
                                       s.stale_after)) {
      any_source_fresh = true;
      break;
    }
  }

  if (!any_source_fresh && !s.last_frame_had_fresh) return;
  s.last_frame_had_fresh = any_source_fresh;

  s.tick_channels.clear();
  s.tick_values.clear();

  s.SetBool(s.idx_pose_valid, pose_ok);

  for (const auto& topic : s.observed_topics) {
    const bool fresh =
        NodeAccess::subscription_fresh(s.node, topic.sub_index, s.stale_after);
    if (!fresh) continue;

    const std::span<const std::byte> message{
        static_cast<const std::byte*>(
            NodeAccess::subscription_value(s.node, topic.sub_index)),
        topic.message_bytes};

    if (topic.is_driver_station) {
      std::array<std::uint64_t, kDriverStationChannelCount> values{};
      std::array<std::uint8_t, kDriverStationChannelCount> present{};
      if (ReadDriverStation(message, values, &present)) {
        for (std::size_t i = 0; i < values.size(); ++i) {
          if (present[i] != 0) s.SetRaw(topic.ds_channels[i], values[i]);
        }
      }
    } else {
      for (const auto& reader : topic.readers) {
        std::uint64_t value = 0;
        if (ReadChannel(reader.channel, message, value)) {
          s.SetRaw(reader.channel_index, value);
        }
      }
    }
  }

  const PageHeader header{
      .stream_id = stream_id_,
      .sequence_id = s.sequence,
      .timestamp_ns = static_cast<std::uint64_t>(s.node.now().nanos()),
      .dictionary_id = s.dictionary_id,
      .channel_count = static_cast<std::uint32_t>(s.dictionary.size())};
  const auto send = [&s](std::span<const std::uint8_t> page) {
    s.studio.send(std::as_bytes(page));
  };
  // The dictionary on the first tick and every 100th, before its values.
  // Tick 0 encodes directly so sequence_id == 0 matches the FlatBuffers
  // default-omission layout checked by golden tests; resends (sequence > 0)
  // patch the three header scalars in the cached immutable pages in place.
  if (s.sequence % kDictionaryResendIntervalTicks == 0) {
    if (s.sequence > 0 && !s.cached_dictionary_pages.empty()) {
      for (auto& page : s.cached_dictionary_pages) {
        flatbuffers::WriteScalar<std::uint64_t>(
            page.bytes.data() + page.stream_id_offset, header.stream_id);
        flatbuffers::WriteScalar<std::uint64_t>(
            page.bytes.data() + page.sequence_id_offset, header.sequence_id);
        flatbuffers::WriteScalar<std::uint64_t>(
            page.bytes.data() + page.timestamp_ns_offset, header.timestamp_ns);
        send(page.bytes);
      }
    } else {
      EncodeDictionaryPages(s.builder, s.dictionary_scratch, header,
                            s.dictionary, send);
    }
  }
  // A producer tick is a keyframe: a channel it does not carry is absent.
  // It cannot fail: every page is bounded (frames_test) and the dictionary
  // is within kMaxChannels (construction).
  const bool encoded = EncodeValuePages(
      s.builder, header, chassis, true, s.tick_channels, s.tick_values, {},
      [&send](std::span<const std::uint8_t> page, const PageSpan&) {
        send(page);
      });
  static_cast<void>(encoded);
  ++s.sequence;
}

std::uint64_t Telemetry::RandomStreamId() {
  constexpr unsigned kHighWordShiftBits = 32;
  std::random_device device;
  const std::uint64_t id =
      (static_cast<std::uint64_t>(device()) << kHighWordShiftBits) | device();
  return id != 0 ? id : 1;
}

void Telemetry::ReportPages(std::string_view summary) {
  if (!summary.empty()) std::cerr << summary;
}

}  // namespace talos::telemetry
