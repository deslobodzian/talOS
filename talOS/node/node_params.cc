#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node/node_impl.h"

namespace talos {

namespace {

const toml::table* SubsystemTable(const config::RobotConfig& config,
                                  const std::string& name) {
  return config::GetSubsystemTable(config, name);
}

}  // namespace

std::optional<std::int64_t> Node::Impl::PeriodUsOverride() const {
  const toml::table* table = SubsystemTable(*config, name);
  if (table == nullptr) return std::nullopt;
  const auto node = (*table)["period_us"];
  if (!node) return std::nullopt;
  const auto value = node.value_exact<std::int64_t>();
  if (!value) {
    throw std::invalid_argument(name + ": period_us must be an integer");
  }
  return value;
}

void Node::Impl::RecordParam(std::string_view subsystem,
                             std::string_view key) const {
  if (started) return;
  introspect::ParamRead read{std::string{subsystem}, std::string{key}};
  if (std::find(params_read.begin(), params_read.end(), read) ==
      params_read.end()) {
    params_read.push_back(std::move(read));
  }
}

namespace detail {

namespace {

template <class Impl>
toml::node_view<const toml::node> LookupParam(
    const Impl& impl, std::string_view key,
    std::optional<std::string_view> subsystem) {
  if (!subsystem) {
    impl.RecordParam(impl.name, key);
    const toml::table* table = SubsystemTable(*impl.config, impl.name);
    if (table == nullptr) return {};
    return table->at_path(key);
  }
  impl.CheckOpen("param_of");
  const toml::table* table =
      config::GetSubsystemTable(*impl.config, std::string{*subsystem});
  if (table == nullptr) {
    throw std::invalid_argument(impl.name + ": param_of('" +
                                std::string{*subsystem} + "', '" +
                                std::string{key} + "'): no [subsystems." +
                                std::string{*subsystem} + "] in the config");
  }
  impl.RecordParam(*subsystem, key);
  return table->at_path(key);
}

std::string_view TypeName(const toml::node& value) {
  switch (value.type()) {
    case toml::node_type::string:
      return "a string";
    case toml::node_type::integer:
      return "an integer";
    case toml::node_type::floating_point:
      return "a float";
    case toml::node_type::boolean:
      return "a boolean";
    case toml::node_type::array:
      return "an array";
    case toml::node_type::table:
      return "a table";
    default:
      return "a date or time";
  }
}

[[noreturn]] void ElementError(const Node& node, std::string_view key,
                               NodeAccess::ParamTable subsystem,
                               std::string_view expected, std::size_t index,
                               const toml::node& element) {
  NodeAccess::param_error(node, key,
                          std::string{expected} + "; element " +
                              std::to_string(index) + " is " +
                              std::string{TypeName(element)},
                          subsystem);
}

std::vector<std::string> StringList(const Node& node, std::string_view key,
                                    NodeAccess::ParamTable subsystem,
                                    const toml::array& array,
                                    std::string_view expected) {
  std::vector<std::string> out;
  out.reserve(array.size());
  for (std::size_t i = 0; i < array.size(); ++i) {
    const toml::value<std::string>* s = array[i].as_string();
    if (s == nullptr) ElementError(node, key, subsystem, expected, i, array[i]);
    out.push_back(s->get());
  }
  return out;
}

std::vector<double> DoubleList(const Node& node, std::string_view key,
                               NodeAccess::ParamTable subsystem,
                               const toml::array& array,
                               std::string_view expected) {
  std::vector<double> out;
  out.reserve(array.size());
  for (std::size_t i = 0; i < array.size(); ++i) {
    const toml::node& element = array[i];
    std::optional<double> d;
    if (element.is_floating_point() || element.is_integer()) {
      d = element.value<double>();
    }
    if (!d) ElementError(node, key, subsystem, expected, i, element);
    if (!std::isfinite(*d)) {
      NodeAccess::param_error(node, key,
                              std::string{expected} + "; element " +
                                  std::to_string(i) + " is not finite",
                              subsystem);
    }
    out.push_back(*d);
  }
  return out;
}

}  // namespace

std::optional<bool> NodeDetail::find_bool(const Node& node,
                                          std::string_view key,
                                          ParamTable subsystem) {
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  if (auto b = value.value_exact<bool>()) return b;
  param_error(node, key, "must be a boolean", subsystem);
}

std::optional<std::int64_t> NodeDetail::find_int(const Node& node,
                                                 std::string_view key,
                                                 ParamTable subsystem) {
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  if (auto i = value.value_exact<std::int64_t>()) return i;
  param_error(node, key, "must be an integer", subsystem);
}

std::optional<double> NodeDetail::find_double(const Node& node,
                                              std::string_view key,
                                              ParamTable subsystem) {
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  if (value.is_floating_point() || value.is_integer()) {
    if (auto d = value.value<double>()) {
      if (!std::isfinite(*d)) {
        param_error(node, key, "must be a finite number", subsystem);
      }
      return d;
    }
  }
  param_error(node, key, "must be a number", subsystem);
}

std::optional<std::string> NodeDetail::find_string(const Node& node,
                                                   std::string_view key,
                                                   ParamTable subsystem) {
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  if (auto s = value.value_exact<std::string>()) return s;
  param_error(node, key, "must be a string", subsystem);
}

std::optional<std::vector<std::string>> NodeDetail::find_string_list(
    const Node& node, std::string_view key, ParamTable subsystem) {
  constexpr std::string_view kExpected = "must be an array of strings";
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  const toml::array* array = value.as_array();
  if (array == nullptr) param_error(node, key, kExpected, subsystem);
  return StringList(node, key, subsystem, *array, kExpected);
}

std::optional<std::vector<double>> NodeDetail::find_double_list(
    const Node& node, std::string_view key, ParamTable subsystem) {
  constexpr std::string_view kExpected = "must be an array of numbers";
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  const toml::array* array = value.as_array();
  if (array == nullptr) param_error(node, key, kExpected, subsystem);
  return DoubleList(node, key, subsystem, *array, kExpected);
}

std::optional<ParamValue> NodeAccess::find_param(const Node& node,
                                                 std::string_view key,
                                                 ParamTable subsystem) {
  const auto value = LookupParam(*node.impl_, key, subsystem);
  if (!value) return std::nullopt;
  if (auto b = value.value_exact<bool>()) return ParamValue{*b};
  if (auto i = value.value_exact<std::int64_t>()) return ParamValue{*i};
  if (value.is_floating_point()) {
    if (auto d = value.value<double>()) {
      if (!std::isfinite(*d)) {
        param_error(node, key, "must be a finite number", subsystem);
      }
      return ParamValue{*d};
    }
  }
  if (auto s = value.value_exact<std::string>()) {
    return ParamValue{*std::move(s)};
  }
  if (const toml::array* array = value.as_array()) {
    constexpr std::string_view kExpected =
        "must be an array of strings or of numbers";
    if (!array->empty() && array->front().is_string()) {
      return ParamValue{StringList(node, key, subsystem, *array, kExpected)};
    }
    return ParamValue{DoubleList(node, key, subsystem, *array, kExpected)};
  }
  param_error(node, key, "must be a boolean, number, string or array",
              subsystem);
}

void NodeDetail::param_error(const Node& node, std::string_view key,
                             std::string_view problem, ParamTable subsystem) {
  const std::string& name = node.impl_->name;
  const std::string table{subsystem.value_or(name)};
  throw std::invalid_argument(name + ": parameter '" + std::string{key} + "' " +
                              std::string{problem} + " in [subsystems." +
                              table + "]");
}

}  // namespace detail
}  // namespace talos
