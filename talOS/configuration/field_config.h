#pragma once

namespace talos::config {

// Optional `[field]`: the field's floor in the field frame, x from 0 to
// length_m and y from 0 to width_m (metres). A file that sets it sets both
// keys, each a finite number above 0. Unset, talOS knows no field size.
struct FieldConfig {
  double length_m{0.0};
  double width_m{0.0};

  bool operator==(const FieldConfig&) const = default;
};

}  // namespace talos::config
