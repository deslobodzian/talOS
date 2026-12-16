#pragma once

// Package-private per-mjData contact filter state shared between :world_rules
// and :plant. Keeps @mujoco out of world_rules.h.

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

struct mjModel_;
struct mjData_;

namespace talos::simulation::mujoco::internal {

struct ContactFilterState {
  std::vector<int> contype;
  std::vector<int> conaffinity;
  std::vector<uint8_t> overridden;
  int override_count{0};
  std::array<std::pair<int, int>, 64> ignored_pairs{};
  std::size_t ignored_pair_count{0};
  const mjData_* registered_data{nullptr};

  ~ContactFilterState() noexcept;
  void Init(const mjModel_& model, const mjData_* data = nullptr);
  void Reset(const mjModel_& model) noexcept;
};

class ScopedContactFilter {
 public:
  ScopedContactFilter(ContactFilterState* state, const mjData_* data) noexcept;
  ~ScopedContactFilter() noexcept;
  ScopedContactFilter(const ScopedContactFilter&) = delete;
  ScopedContactFilter& operator=(const ScopedContactFilter&) = delete;

 private:
  ContactFilterState* prev_state_{nullptr};
  const mjData_* prev_data_{nullptr};
};

}  // namespace talos::simulation::mujoco::internal
