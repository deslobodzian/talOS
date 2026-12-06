// The dynamic actions section of node_api.h: talos::DynamicActions held per
// node and addressed by index.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>
#include <vector>

#include "talOS/devices/dynamic_action.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node_api/internal.h"
#include "talOS/node_api/node_api.h"

namespace talos::node_api {
namespace {

constexpr bool SameCompareOp(std::int32_t abi, DynamicCompareOp op) {
  return abi == static_cast<std::int32_t>(op);
}
static_assert(
    SameCompareOp(TALOS_DYNAMIC_COMPARE_EQUALS, DynamicCompareOp::kEquals) &&
    SameCompareOp(TALOS_DYNAMIC_COMPARE_NOT_EQUALS,
                  DynamicCompareOp::kNotEquals) &&
    SameCompareOp(TALOS_DYNAMIC_COMPARE_AT_LEAST, DynamicCompareOp::kAtLeast) &&
    SameCompareOp(TALOS_DYNAMIC_COMPARE_AT_MOST, DynamicCompareOp::kAtMost));

struct DynamicActionsStore {
  explicit DynamicActionsStore(Node& /*node*/) {}
  std::vector<std::unique_ptr<DynamicActions>> sets;
};

std::size_t Index(std::int64_t index) {
  if (index < 0) throw std::out_of_range("negative index");
  return static_cast<std::size_t>(index);
}

DynamicActions& Get(TalosNode* node, std::int64_t index) {
  auto* store =
      static_cast<DynamicActionsStore*>(detail::NodeAccess::find_extension(
          AsNode(node), typeid(DynamicActionsStore)));
  if (store == nullptr || index < 0 ||
      static_cast<std::size_t>(index) >= store->sets.size()) {
    throw std::out_of_range("no dynamic actions at index " +
                            std::to_string(index));
  }
  return *store->sets[static_cast<std::size_t>(index)];
}

const DynamicActions& GetConst(const TalosNode* node, std::int64_t index) {
  auto* store = static_cast<const DynamicActionsStore*>(
      detail::NodeAccess::find_extension(AsNode(node),
                                         typeid(DynamicActionsStore)));
  if (store == nullptr || index < 0 ||
      static_cast<std::size_t>(index) >= store->sets.size()) {
    throw std::out_of_range("no dynamic actions at index " +
                            std::to_string(index));
  }
  return *store->sets[static_cast<std::size_t>(index)];
}

DynamicFieldValue ParseFieldValue(const nlohmann::json& value,
                                  std::string_view where) {
  if (value.is_boolean()) return DynamicFieldValue{value.get<bool>()};
  if (value.is_number_unsigned()) {
    const auto u = value.get<std::uint64_t>();
    if (u >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      return DynamicFieldValue{u};
    }
    return DynamicFieldValue{static_cast<std::int64_t>(u)};
  }
  if (value.is_number_integer()) {
    return DynamicFieldValue{value.get<std::int64_t>()};
  }
  if (value.is_number_float()) {
    return DynamicFieldValue{value.get<double>()};
  }
  if (value.is_string()) {
    return DynamicFieldValue{value.get<std::string>()};
  }
  throw std::invalid_argument(
      std::string{where} +
      ": field value must be a bool, integer, float, or string");
}

std::map<std::string, DynamicFieldValue> ParseFieldMap(
    const nlohmann::json& obj, std::string_view where) {
  if (!obj.is_object()) {
    throw std::invalid_argument(std::string{where} + " must be a JSON object");
  }
  std::map<std::string, DynamicFieldValue> out;
  for (const auto& [key, val] : obj.items()) {
    out.emplace(key, ParseFieldValue(val, std::string{where} + "." + key));
  }
  return out;
}

DynamicCompareOp ParseCompareOp(const nlohmann::json& op,
                                std::string_view where) {
  if (op.is_number_integer() && !op.is_boolean()) {
    if (op.is_number_unsigned()) {
      const auto u = op.get<std::uint64_t>();
      if (u <= TALOS_DYNAMIC_COMPARE_AT_MOST) {
        return static_cast<DynamicCompareOp>(u);
      }
      throw std::invalid_argument(std::string{where} + ": unknown compare op " +
                                  std::to_string(u));
    }
    const auto i = op.get<std::int64_t>();
    if (i >= TALOS_DYNAMIC_COMPARE_EQUALS &&
        i <= TALOS_DYNAMIC_COMPARE_AT_MOST) {
      return static_cast<DynamicCompareOp>(i);
    }
    throw std::invalid_argument(std::string{where} + ": unknown compare op " +
                                std::to_string(i));
  }
  if (op.is_string()) {
    const std::string s = op.get<std::string>();
    if (s == "equals" || s == "==") return DynamicCompareOp::kEquals;
    if (s == "not_equals" || s == "!=") return DynamicCompareOp::kNotEquals;
    if (s == "at_least" || s == ">=") return DynamicCompareOp::kAtLeast;
    if (s == "at_most" || s == "<=") return DynamicCompareOp::kAtMost;
    throw std::invalid_argument(std::string{where} + ": unknown compare op '" +
                                s + "'");
  }
  throw std::invalid_argument(std::string{where} +
                              ": compare op must be an integer or string");
}

DynamicUntilSpec ParseUntilSpec(const nlohmann::json& obj,
                                std::string_view where) {
  if (!obj.is_object()) {
    throw std::invalid_argument(std::string{where} + " must be a JSON object");
  }
  for (const auto& [key, _] : obj.items()) {
    if (key != "topic" && key != "field" && key != "op" && key != "value") {
      throw std::invalid_argument(std::string{where} + ": unknown key '" + key +
                                  "'");
    }
  }
  DynamicUntilSpec out;
  if (const auto it = obj.find("topic"); it != obj.end() && !it->is_null()) {
    if (!it->is_string()) {
      throw std::invalid_argument(std::string{where} +
                                  ".topic must be a string");
    }
    out.topic = it->get<std::string>();
  }
  const auto field_it = obj.find("field");
  if (field_it == obj.end() || !field_it->is_string()) {
    throw std::invalid_argument(std::string{where} + ".field must be a string");
  }
  out.field = field_it->get<std::string>();
  if (const auto it = obj.find("op"); it != obj.end() && !it->is_null()) {
    out.op = ParseCompareOp(*it, std::string{where} + ".op");
  }
  const auto value_it = obj.find("value");
  if (value_it == obj.end()) {
    throw std::invalid_argument(std::string{where} + ".value is required");
  }
  out.value = ParseFieldValue(*value_it, std::string{where} + ".value");
  return out;
}

class DuplicateKeyChecker final : public nlohmann::json_sax<nlohmann::json> {
 public:
  bool null() override { return true; }
  bool boolean(bool /*val*/) override { return true; }
  bool number_integer(number_integer_t /*val*/) override { return true; }
  bool number_unsigned(number_unsigned_t /*val*/) override { return true; }
  bool number_float(number_float_t /*val*/, const string_t& /*s*/) override {
    return true;
  }
  bool string(string_t& /*val*/) override { return true; }
  bool binary(binary_t& /*val*/) override { return true; }
  bool start_object(std::size_t /*elements*/) override {
    seen_keys_.emplace_back();
    return true;
  }
  bool key(string_t& val) override {
    if (!seen_keys_.empty() && !seen_keys_.back().insert(val).second) {
      duplicate_key_ = val;
      return false;
    }
    return true;
  }
  bool end_object() override {
    if (!seen_keys_.empty()) seen_keys_.pop_back();
    return true;
  }
  bool start_array(std::size_t /*elements*/) override { return true; }
  bool end_array() override { return true; }
  bool parse_error(std::size_t /*position*/, const std::string& /*last_token*/,
                   const nlohmann::json::exception& ex) override {
    parse_error_ = ex.what();
    return false;
  }

  const std::optional<std::string>& duplicate_key() const {
    return duplicate_key_;
  }
  const std::string& parse_error() const { return parse_error_; }

 private:
  std::vector<std::set<std::string>> seen_keys_;
  std::optional<std::string> duplicate_key_;
  std::string parse_error_;
};

std::vector<DynamicActionSpec> ParseSpecsJson(const char* specs_json) {
  const std::string_view input{NonNull(specs_json, "specs_json")};
  DuplicateKeyChecker checker;
  if (!nlohmann::json::sax_parse(input.begin(), input.end(), &checker)) {
    if (const auto& dup = checker.duplicate_key(); dup.has_value()) {
      throw std::invalid_argument("specs_json: duplicate key '" + *dup + "'");
    }
    throw std::invalid_argument("specs_json: " +
                                (checker.parse_error().empty()
                                     ? std::string{"invalid JSON"}
                                     : checker.parse_error()));
  }
  const nlohmann::json root = nlohmann::json::parse(input);
  if (!root.is_array()) {
    throw std::invalid_argument("specs_json must be a JSON array");
  }
  std::vector<DynamicActionSpec> specs;
  specs.reserve(root.size());
  for (std::size_t i = 0; i < root.size(); ++i) {
    const nlohmann::json& item = root[i];
    const std::string where = "specs[" + std::to_string(i) + "]";
    if (!item.is_object()) {
      throw std::invalid_argument(where + " must be a JSON object");
    }
    for (const auto& [key, _] : item.items()) {
      if (key != "name" && key != "subsystem" && key != "source" &&
          key != "target" && key != "defaults" && key != "until") {
        throw std::invalid_argument(where + ": unknown key '" + key + "'");
      }
    }
    DynamicActionSpec spec;
    const auto name_it = item.find("name");
    if (name_it == item.end() || !name_it->is_string()) {
      throw std::invalid_argument(where + ".name must be a string");
    }
    spec.name = name_it->get<std::string>();

    const auto sub_it = item.find("subsystem");
    if (sub_it == item.end() || !sub_it->is_string()) {
      throw std::invalid_argument(where + ".subsystem must be a string");
    }
    spec.subsystem = sub_it->get<std::string>();

    if (const auto it = item.find("source");
        it != item.end() && !it->is_null()) {
      if (!it->is_string()) {
        throw std::invalid_argument(where + ".source must be a string");
      }
      spec.source = it->get<std::string>();
    }

    const auto target_it = item.find("target");
    if (target_it == item.end()) {
      throw std::invalid_argument(where + ".target is required");
    }
    spec.target = ParseFieldMap(*target_it, where + ".target");

    if (const auto it = item.find("defaults");
        it != item.end() && !it->is_null()) {
      spec.defaults = ParseFieldMap(*it, where + ".defaults");
    }

    if (const auto it = item.find("until");
        it != item.end() && !it->is_null()) {
      spec.until = ParseUntilSpec(*it, where + ".until");
    }
    specs.push_back(std::move(spec));
  }
  return specs;
}

}  // namespace
}  // namespace talos::node_api

using namespace talos::node_api;

extern "C" {

int64_t talos_dynamic_actions_open(TalosNode* node, const char* specs_json) {
  return Guard<int64_t>(-1, [&] {
    talos::Node& n = AsNode(node);
    const std::vector<talos::DynamicActionSpec> specs =
        ParseSpecsJson(specs_json);
    const std::size_t endpoints_before =
        talos::detail::NodeAccess::endpoint_count(n);
    try {
      auto actions = std::make_unique<talos::DynamicActions>(n, specs);
      auto& sets = n.extension<DynamicActionsStore>().sets;
      sets.push_back(std::move(actions));
      return static_cast<int64_t>(sets.size() - 1);
    } catch (const std::exception& e) {
      if (talos::detail::NodeAccess::endpoint_count(n) != endpoints_before) {
        talos::detail::FailHostedNode(n, "DynamicActions", e.what());
      }
      throw;
    } catch (...) {
      if (talos::detail::NodeAccess::endpoint_count(n) != endpoints_before) {
        talos::detail::FailHostedNode(n, "DynamicActions", "unknown error");
      }
      throw;
    }
  });
}

int32_t talos_dynamic_actions_bound(const TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR,
                        [&] { return GetConst(node, index).bound() ? 1 : 0; });
}

int64_t talos_dynamic_actions_action_count(const TalosNode* node,
                                           int64_t index) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(GetConst(node, index).action_count());
  });
}

int64_t talos_dynamic_actions_lane_count(const TalosNode* node, int64_t index) {
  return Guard<int64_t>(-1, [&] {
    return static_cast<int64_t>(GetConst(node, index).lane_count());
  });
}

int64_t talos_dynamic_actions_lane_of(const TalosNode* node, int64_t index,
                                      int64_t action_index) {
  return Guard<int64_t>(-1, [&] {
    const talos::DynamicActions& actions = GetConst(node, index);
    const std::size_t idx = Index(action_index);
    if (idx >= actions.action_count()) {
      throw std::out_of_range("action index " + std::to_string(idx) +
                              " out of range");
    }
    return static_cast<int64_t>(actions.lane_of(idx));
  });
}

int32_t talos_dynamic_actions_find_action(const TalosNode* node, int64_t index,
                                          const char* name,
                                          int64_t* out_action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_action_index == nullptr) {
      throw std::invalid_argument("null out_action_index");
    }
    const auto found =
        GetConst(node, index).find_action(NonNull(name, "action name"));
    if (!found) return 0;
    *out_action_index = static_cast<int64_t>(*found);
    return 1;
  });
}

int32_t talos_dynamic_actions_find_lane(const TalosNode* node, int64_t index,
                                        const char* subsystem,
                                        const char* source,
                                        int64_t* out_lane_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    if (out_lane_index == nullptr) {
      throw std::invalid_argument("null out_lane_index");
    }
    const auto found = GetConst(node, index)
                           .find_lane(NonNull(subsystem, "subsystem"),
                                      NonNull(source, "source"));
    if (!found) return 0;
    *out_lane_index = static_cast<int64_t>(*found);
    return 1;
  });
}

int32_t talos_dynamic_actions_send(TalosNode* node, int64_t index,
                                   int64_t action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return Get(node, index).send(Index(action_index)) ? 1 : 0;
  });
}

int32_t talos_dynamic_actions_release_lane(TalosNode* node, int64_t index,
                                           int64_t lane_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return Get(node, index).release_lane(Index(lane_index)) ? 1 : 0;
  });
}

int32_t talos_dynamic_actions_release_action(TalosNode* node, int64_t index,
                                             int64_t action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return Get(node, index).release_action(Index(action_index)) ? 1 : 0;
  });
}

int32_t talos_dynamic_actions_release_all(TalosNode* node, int64_t index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    Get(node, index).release_all();
    return TALOS_OK;
  });
}

int32_t talos_dynamic_actions_has_until(const TalosNode* node, int64_t index,
                                        int64_t action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return GetConst(node, index).has_until(Index(action_index)) ? 1 : 0;
  });
}

int32_t talos_dynamic_actions_until_fresh(const TalosNode* node, int64_t index,
                                          int64_t action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return GetConst(node, index).until_fresh(Index(action_index)) ? 1 : 0;
  });
}

int32_t talos_dynamic_actions_until_satisfied(const TalosNode* node,
                                              int64_t index,
                                              int64_t action_index) {
  return Guard<int32_t>(TALOS_ERR, [&] {
    return GetConst(node, index).until_satisfied(Index(action_index)) ? 1 : 0;
  });
}

}  // extern "C"
