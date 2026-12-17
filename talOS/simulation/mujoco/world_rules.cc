#include "talOS/simulation/mujoco/world_rules.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

#include "talOS/simulation/mujoco/world_rules_internal.h"

namespace talos::simulation::mujoco {

namespace {

constexpr std::size_t kMaxIgnoredBodyPairs = 64;
constexpr std::size_t kMaxStandaloneGeomOverrides = 128;
constexpr std::size_t kMaxStandaloneBodyPairs = 32;

struct BodyPair {
  int a{-1};
  int b{-1};
};

BodyPair CanonicalPair(int body1, int body2) noexcept {
  return body1 <= body2 ? BodyPair{body1, body2} : BodyPair{body2, body1};
}

int DefaultBitmaskFilter(const mjModel* m, int g1, int g2) noexcept {
  const int ct1 = m->geom_contype[g1];
  const int ca1 = m->geom_conaffinity[g1];
  const int ct2 = m->geom_contype[g2];
  const int ca2 = m->geom_conaffinity[g2];
  return (!(ct1 & ca2) && !(ct2 & ca1)) ? 1 : 0;
}

thread_local internal::ContactFilterState* tls_active_filter = nullptr;
thread_local const mjData* tls_active_data = nullptr;

// Fallback table for standalone raw mjData callers outside MujocoPlant (zero
// heap allocations). Fast-path atomic count avoids locking when unused.
struct StandaloneGeomOverride {
  const mjData* data{nullptr};
  int geom{-1};
  int contype{0};
  int conaffinity{0};
};

struct StandaloneBodyPair {
  const mjData* data{nullptr};
  int a{-1};
  int b{-1};
};

std::mutex standalone_mutex;
std::atomic<int> standalone_active_count{0};
std::array<StandaloneGeomOverride, kMaxStandaloneGeomOverrides>
    standalone_geoms{};
std::size_t standalone_geom_count{0};
std::array<StandaloneBodyPair, kMaxStandaloneBodyPairs> standalone_pairs{};
std::size_t standalone_pair_count{0};

// Registry mapping live MujocoPlant mjData* -> ContactFilterState* so queries
// and mutations work identically outside Step() too. Never touched inside the
// hot tls_active_data == d fast path.
std::mutex plant_registry_mutex;
std::atomic<int> plant_registry_count{0};
std::vector<std::pair<const mjData*, internal::ContactFilterState*>>
    plant_filter_registry;

internal::ContactFilterState* FindRegisteredFilterLocked(
    const mjData* d) noexcept {
  for (const auto& [key, state] : plant_filter_registry) {
    if (key == d) return state;
  }
  return nullptr;
}

bool ApplyGeomOverride(internal::ContactFilterState& s, int geom_id,
                       int contype, int conaffinity) noexcept {
  const std::size_t idx = static_cast<std::size_t>(geom_id);
  if (idx >= s.contype.size()) return false;
  s.contype[idx] = contype;
  s.conaffinity[idx] = conaffinity;
  if (s.overridden[idx] == 0) {
    s.overridden[idx] = 1;
    ++s.override_count;
  }
  return true;
}

void RemoveGeomOverride(const mjModel& model, internal::ContactFilterState& s,
                        int geom_id) noexcept {
  const std::size_t idx = static_cast<std::size_t>(geom_id);
  if (idx >= s.contype.size()) return;
  s.contype[idx] = model.geom_contype[geom_id];
  s.conaffinity[idx] = model.geom_conaffinity[geom_id];
  if (s.overridden[idx] != 0) {
    s.overridden[idx] = 0;
    if (s.override_count > 0) --s.override_count;
  }
}

bool AddIgnoredPair(internal::ContactFilterState& s, BodyPair pair) noexcept {
  for (std::size_t i = 0; i < s.ignored_pair_count; ++i) {
    if (s.ignored_pairs[i].first == pair.a &&
        s.ignored_pairs[i].second == pair.b) {
      return true;
    }
  }
  if (s.ignored_pair_count >= kMaxIgnoredBodyPairs) return false;
  s.ignored_pairs[s.ignored_pair_count++] = {pair.a, pair.b};
  return true;
}

void RemoveIgnoredPair(internal::ContactFilterState& s,
                       BodyPair pair) noexcept {
  for (std::size_t i = 0; i < s.ignored_pair_count; ++i) {
    if (s.ignored_pairs[i].first == pair.a &&
        s.ignored_pairs[i].second == pair.b) {
      s.ignored_pairs[i] = s.ignored_pairs[--s.ignored_pair_count];
      return;
    }
  }
}

bool StateHasIgnoredBody(const internal::ContactFilterState& s,
                         int body_id) noexcept {
  for (std::size_t i = 0; i < s.ignored_pair_count; ++i) {
    if (s.ignored_pairs[i].first == body_id ||
        s.ignored_pairs[i].second == body_id) {
      return true;
    }
  }
  return false;
}

int FilterWithState(const mjModel* m, const internal::ContactFilterState& s,
                    int g1, int g2) noexcept {
  if (s.ignored_pair_count > 0) {
    const BodyPair pair = CanonicalPair(m->geom_bodyid[g1], m->geom_bodyid[g2]);
    for (std::size_t i = 0; i < s.ignored_pair_count; ++i) {
      if (s.ignored_pairs[i].first == pair.a &&
          s.ignored_pairs[i].second == pair.b) {
        return 1;
      }
    }
  }
  if (s.override_count == 0) {
    return DefaultBitmaskFilter(m, g1, g2);
  }
  const int ct1 = (g1 >= 0 && static_cast<std::size_t>(g1) < s.contype.size())
                      ? s.contype[static_cast<std::size_t>(g1)]
                      : m->geom_contype[g1];
  const int ca1 =
      (g1 >= 0 && static_cast<std::size_t>(g1) < s.conaffinity.size())
          ? s.conaffinity[static_cast<std::size_t>(g1)]
          : m->geom_conaffinity[g1];
  const int ct2 = (g2 >= 0 && static_cast<std::size_t>(g2) < s.contype.size())
                      ? s.contype[static_cast<std::size_t>(g2)]
                      : m->geom_contype[g2];
  const int ca2 =
      (g2 >= 0 && static_cast<std::size_t>(g2) < s.conaffinity.size())
          ? s.conaffinity[static_cast<std::size_t>(g2)]
          : m->geom_conaffinity[g2];
  return (!(ct1 & ca2) && !(ct2 & ca1)) ? 1 : 0;
}

int FilterStandalone(const mjModel* m, const mjData* d, int g1,
                     int g2) noexcept {
  std::lock_guard<std::mutex> lock(standalone_mutex);
  if (standalone_pair_count > 0) {
    const BodyPair pair = CanonicalPair(m->geom_bodyid[g1], m->geom_bodyid[g2]);
    for (std::size_t i = 0; i < standalone_pair_count; ++i) {
      if (standalone_pairs[i].data == d && standalone_pairs[i].a == pair.a &&
          standalone_pairs[i].b == pair.b) {
        return 1;
      }
    }
  }
  int ct1 = m->geom_contype[g1];
  int ca1 = m->geom_conaffinity[g1];
  int ct2 = m->geom_contype[g2];
  int ca2 = m->geom_conaffinity[g2];
  for (std::size_t i = 0; i < standalone_geom_count; ++i) {
    const StandaloneGeomOverride& entry = standalone_geoms[i];
    if (entry.data != d) continue;
    if (entry.geom == g1) {
      ct1 = entry.contype;
      ca1 = entry.conaffinity;
    } else if (entry.geom == g2) {
      ct2 = entry.contype;
      ca2 = entry.conaffinity;
    }
  }
  return (!(ct1 & ca2) && !(ct2 & ca1)) ? 1 : 0;
}

int ContactFilterCallback(const mjModel* m, mjData* d, int g1, int g2) {
  if (tls_active_filter != nullptr && tls_active_data == d) {
    const internal::ContactFilterState& s = *tls_active_filter;
    if (s.override_count == 0 && s.ignored_pair_count == 0) {
      return DefaultBitmaskFilter(m, g1, g2);
    }
    return FilterWithState(m, s, g1, g2);
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (const internal::ContactFilterState* reg = FindRegisteredFilterLocked(d);
        reg != nullptr) {
      if (reg->override_count == 0 && reg->ignored_pair_count == 0) {
        return DefaultBitmaskFilter(m, g1, g2);
      }
      return FilterWithState(m, *reg, g1, g2);
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) == 0) {
    return DefaultBitmaskFilter(m, g1, g2);
  }
  return FilterStandalone(m, d, g1, g2);
}

void EnsureContactFilterInstalled() noexcept {
  static std::once_flag once;
  std::call_once(once, []() { mjcb_contactfilter = ContactFilterCallback; });
}

}  // namespace

namespace internal {

ContactFilterState::~ContactFilterState() noexcept {
  if (registered_data == nullptr) return;
  std::lock_guard<std::mutex> lock(plant_registry_mutex);
  for (std::size_t i = 0; i < plant_filter_registry.size(); ++i) {
    if (plant_filter_registry[i].second == this) {
      plant_filter_registry[i] = plant_filter_registry.back();
      plant_filter_registry.pop_back();
      plant_registry_count.store(static_cast<int>(plant_filter_registry.size()),
                                 std::memory_order_release);
      break;
    }
  }
  registered_data = nullptr;
}

void ContactFilterState::Init(const mjModel_& model, const mjData_* data) {
  EnsureContactFilterInstalled();
  const std::size_t ngeom =
      model.ngeom > 0 ? static_cast<std::size_t>(model.ngeom) : 0;
  contype.resize(ngeom);
  conaffinity.resize(ngeom);
  overridden.assign(ngeom, 0);
  for (std::size_t g = 0; g < ngeom; ++g) {
    contype[g] = model.geom_contype[g];
    conaffinity[g] = model.geom_conaffinity[g];
  }
  override_count = 0;
  ignored_pair_count = 0;
  if (data != nullptr) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    registered_data = data;
    for (auto& [key, state] : plant_filter_registry) {
      if (state == this) {
        key = data;
        return;
      }
    }
    plant_filter_registry.emplace_back(data, this);
    plant_registry_count.store(static_cast<int>(plant_filter_registry.size()),
                               std::memory_order_release);
  }
}

void ContactFilterState::Reset(const mjModel_& model) noexcept {
  if (override_count > 0) {
    const std::size_t ngeom =
        std::min(contype.size(),
                 model.ngeom > 0 ? static_cast<std::size_t>(model.ngeom) : 0);
    for (std::size_t g = 0; g < ngeom; ++g) {
      if (overridden[g] != 0) {
        contype[g] = model.geom_contype[g];
        conaffinity[g] = model.geom_conaffinity[g];
        overridden[g] = 0;
      }
    }
    override_count = 0;
  }
  ignored_pair_count = 0;
}

ScopedContactFilter::ScopedContactFilter(ContactFilterState* state,
                                         const mjData_* data) noexcept
    : prev_state_(tls_active_filter), prev_data_(tls_active_data) {
  EnsureContactFilterInstalled();
  tls_active_filter = state;
  tls_active_data = data;
}

ScopedContactFilter::~ScopedContactFilter() noexcept {
  tls_active_filter = prev_state_;
  tls_active_data = prev_data_;
}

}  // namespace internal

bool SetGeomContactOverride(const mjModel_& model, mjData_& data, int geom_id,
                            int contype, int conaffinity) noexcept {
  if (geom_id < 0 || geom_id >= model.ngeom) return false;
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    return ApplyGeomOverride(*tls_active_filter, geom_id, contype, conaffinity);
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (internal::ContactFilterState* reg = FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      return ApplyGeomOverride(*reg, geom_id, contype, conaffinity);
    }
  }
  EnsureContactFilterInstalled();
  std::lock_guard<std::mutex> lock(standalone_mutex);
  for (std::size_t i = 0; i < standalone_geom_count; ++i) {
    if (standalone_geoms[i].data == &data &&
        standalone_geoms[i].geom == geom_id) {
      standalone_geoms[i].contype = contype;
      standalone_geoms[i].conaffinity = conaffinity;
      return true;
    }
  }
  if (standalone_geom_count >= standalone_geoms.size()) return false;
  standalone_geoms[standalone_geom_count++] =
      StandaloneGeomOverride{&data, geom_id, contype, conaffinity};
  standalone_active_count.fetch_add(1, std::memory_order_release);
  return true;
}

void ClearGeomContactOverride(const mjModel_& model, mjData_& data,
                              int geom_id) noexcept {
  if (geom_id < 0 || geom_id >= model.ngeom) return;
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    RemoveGeomOverride(model, *tls_active_filter, geom_id);
    return;
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (internal::ContactFilterState* reg = FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      RemoveGeomOverride(model, *reg, geom_id);
      return;
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) == 0) return;
  std::lock_guard<std::mutex> lock(standalone_mutex);
  for (std::size_t i = 0; i < standalone_geom_count; ++i) {
    if (standalone_geoms[i].data == &data &&
        standalone_geoms[i].geom == geom_id) {
      standalone_geoms[i] = standalone_geoms[--standalone_geom_count];
      standalone_active_count.fetch_sub(1, std::memory_order_release);
      return;
    }
  }
}

bool AddBodyPairContactIgnore(mjData_& data, int body1, int body2) noexcept {
  if (body1 < 0 || body2 < 0 || body1 == body2) return false;
  const BodyPair pair = CanonicalPair(body1, body2);
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    return AddIgnoredPair(*tls_active_filter, pair);
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (internal::ContactFilterState* reg = FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      return AddIgnoredPair(*reg, pair);
    }
  }
  EnsureContactFilterInstalled();
  std::lock_guard<std::mutex> lock(standalone_mutex);
  for (std::size_t i = 0; i < standalone_pair_count; ++i) {
    if (standalone_pairs[i].data == &data && standalone_pairs[i].a == pair.a &&
        standalone_pairs[i].b == pair.b) {
      return true;
    }
  }
  if (standalone_pair_count >= standalone_pairs.size()) return false;
  standalone_pairs[standalone_pair_count++] =
      StandaloneBodyPair{&data, pair.a, pair.b};
  standalone_active_count.fetch_add(1, std::memory_order_release);
  return true;
}

void RemoveBodyPairContactIgnore(mjData_& data, int body1, int body2) noexcept {
  if (body1 < 0 || body2 < 0 || body1 == body2) return;
  const BodyPair pair = CanonicalPair(body1, body2);
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    RemoveIgnoredPair(*tls_active_filter, pair);
    return;
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (internal::ContactFilterState* reg = FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      RemoveIgnoredPair(*reg, pair);
      return;
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) == 0) return;
  std::lock_guard<std::mutex> lock(standalone_mutex);
  for (std::size_t i = 0; i < standalone_pair_count; ++i) {
    if (standalone_pairs[i].data == &data && standalone_pairs[i].a == pair.a &&
        standalone_pairs[i].b == pair.b) {
      standalone_pairs[i] = standalone_pairs[--standalone_pair_count];
      standalone_active_count.fetch_sub(1, std::memory_order_release);
      return;
    }
  }
}

bool BodyHasAnyContactIgnore(const mjData_& data, int body_id) noexcept {
  if (body_id < 0) return false;
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    return StateHasIgnoredBody(*tls_active_filter, body_id);
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (const internal::ContactFilterState* reg =
            FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      return StateHasIgnoredBody(*reg, body_id);
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(standalone_mutex);
    for (std::size_t i = 0; i < standalone_pair_count; ++i) {
      if (standalone_pairs[i].data == &data &&
          (standalone_pairs[i].a == body_id ||
           standalone_pairs[i].b == body_id)) {
        return true;
      }
    }
  }
  return false;
}

EffectiveGeomContact GetEffectiveGeomContact(const mjModel_& model,
                                             const mjData_& data,
                                             int geom_id) noexcept {
  if (geom_id < 0 || geom_id >= model.ngeom) return {};
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    const internal::ContactFilterState& s = *tls_active_filter;
    const std::size_t idx = static_cast<std::size_t>(geom_id);
    if (idx < s.contype.size()) {
      return {s.contype[idx], s.conaffinity[idx]};
    }
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (const internal::ContactFilterState* reg =
            FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      const std::size_t idx = static_cast<std::size_t>(geom_id);
      if (idx < reg->contype.size()) {
        return {reg->contype[idx], reg->conaffinity[idx]};
      }
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(standalone_mutex);
    for (std::size_t i = 0; i < standalone_geom_count; ++i) {
      if (standalone_geoms[i].data == &data &&
          standalone_geoms[i].geom == geom_id) {
        return {standalone_geoms[i].contype, standalone_geoms[i].conaffinity};
      }
    }
  }
  return {model.geom_contype[geom_id], model.geom_conaffinity[geom_id]};
}

void ClearAllContactOverrides(const mjModel_& model, mjData_& data) noexcept {
  if (tls_active_filter != nullptr && tls_active_data == &data) {
    tls_active_filter->Reset(model);
    return;
  }
  if (plant_registry_count.load(std::memory_order_acquire) > 0) {
    std::lock_guard<std::mutex> lock(plant_registry_mutex);
    if (internal::ContactFilterState* reg = FindRegisteredFilterLocked(&data);
        reg != nullptr) {
      reg->Reset(model);
      return;
    }
  }
  if (standalone_active_count.load(std::memory_order_acquire) == 0) return;
  std::lock_guard<std::mutex> lock(standalone_mutex);
  int removed = 0;
  for (std::size_t i = 0; i < standalone_geom_count;) {
    if (standalone_geoms[i].data == &data) {
      standalone_geoms[i] = standalone_geoms[--standalone_geom_count];
      ++removed;
    } else {
      ++i;
    }
  }
  for (std::size_t i = 0; i < standalone_pair_count;) {
    if (standalone_pairs[i].data == &data) {
      standalone_pairs[i] = standalone_pairs[--standalone_pair_count];
      ++removed;
    } else {
      ++i;
    }
  }
  if (removed > 0) {
    standalone_active_count.fetch_sub(removed, std::memory_order_release);
  }
}

}  // namespace talos::simulation::mujoco
