#pragma once

#include <memory>

#include "talOS/node/node.h"

namespace talos::teleop {

class Teleop {
 public:
  explicit Teleop(talos::Node& node);
  ~Teleop();

  Teleop(const Teleop&) = delete;
  Teleop& operator=(const Teleop&) = delete;
  Teleop(Teleop&&) noexcept;
  Teleop& operator=(Teleop&&) noexcept;

  void update();

 private:
  struct Impl;

  std::unique_ptr<Impl> impl_;
};

}  // namespace talos::teleop
