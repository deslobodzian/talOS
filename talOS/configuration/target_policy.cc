#include "talOS/configuration/target_policy.h"

#include <algorithm>
#include <string>
#include <vector>

namespace talos::config {

std::vector<std::string> TargetPolicy::Sources() const {
  std::vector<std::string> out;
  for (const auto* mode : {&teleop, &autonomous, &test}) {
    for (const auto& source : *mode) {
      if (std::find(out.begin(), out.end(), source) == out.end()) {
        out.push_back(source);
      }
    }
  }
  return out;
}

}  // namespace talos::config
