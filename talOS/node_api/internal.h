#pragma once

// Shared by node_api.cc and node_api_testing.cc: error capture and the
// callback adapters.

#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

#include "talOS/node/node.h"
#include "talOS/node_api/node_api.h"
#include "talOS/schema/identity.h"

namespace talos::node_api {

void SetError(std::string message);
void ClearError();
const std::string& LastError();

// Runs `body`, turning any exception into `failure` plus talos_last_error().
template <class R, class F>
R Guard(R failure, F&& body) noexcept {
  try {
    ClearError();
    return std::forward<F>(body)();
  } catch (const std::exception& e) {
    SetError(e.what());
  } catch (...) {
    SetError("unknown error");
  }
  return failure;
}

inline Node& AsNode(TalosNode* node) {
  if (node == nullptr) throw std::invalid_argument("null TalosNode");
  return *reinterpret_cast<Node*>(node);
}
inline const Node& AsNode(const TalosNode* node) {
  if (node == nullptr) throw std::invalid_argument("null TalosNode");
  return *reinterpret_cast<const Node*>(node);
}
inline TalosNode* AsHandle(Node& node) {
  return reinterpret_cast<TalosNode*>(&node);
}

inline const char* NonNull(const char* text, const char* what) {
  if (text == nullptr) {
    throw std::invalid_argument(std::string{what} + " is NULL");
  }
  return text;
}

inline std::size_t Index(std::int64_t index) {
  if (index < 0) throw std::out_of_range("negative index");
  return static_cast<std::size_t>(index);
}

// A TalosSchema as the identity the C++ registration takes.
inline schema::Identity Schema(const TalosSchema* schema) {
  if (schema == nullptr || schema->name == nullptr) {
    throw std::invalid_argument("null TalosSchema");
  }
  if (schema->bfbs == nullptr && schema->bfbs_size != 0) {
    throw std::invalid_argument("TalosSchema bfbs is null");
  }
  return schema::Identity{
      schema->name, schema->hash,
      schema->bfbs_size == 0
          ? std::string{}
          : std::string{static_cast<const char*>(schema->bfbs),
                        schema->bfbs_size}};
}

// A callback's non-zero return becomes an exception on the C++ side. When
// the callback failed because a talos_* call it made failed, that call's
// error is the reason and is kept; otherwise the caller keeps the real
// error.
inline void Check(std::int32_t status, const char* what) {
  if (status == 0) return;
  std::string message = std::string{what} + " failed";
  if (!LastError().empty()) message += ": " + LastError();
  throw std::runtime_error(message);
}

inline std::function<void()> Callback(TalosCallback fn, void* user,
                                      const char* what) {
  if (fn == nullptr) {
    throw std::invalid_argument(std::string{what} + " is NULL");
  }
  return [fn, user, what] { Check(fn(user), what); };
}

// The caller builds and owns its object; the framework holds nothing.
inline detail::InstanceFactory MakeFactory(TalosFactory factory, void* user) {
  if (factory == nullptr) throw std::invalid_argument("null TalosFactory");
  return [factory, user](Node& node) -> detail::Instance {
    Check(factory(AsHandle(node), user), "node factory");
    return nullptr;
  };
}

}  // namespace talos::node_api
