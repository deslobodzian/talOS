#pragma once

#include <optional>
#include <string>

#include "talOS/node/node.h"

namespace talos::node_binary_test_support {

std::string Runfile(const char* env);

struct Result {
  int status;
  std::string output;
};

Result RunBinary(const std::string& args,
                 const char* binary = "TALOS_TEST_NODE");

std::string ConfigFlag();

std::string TempFile(const std::string& name);

// For its scope, a shared-memory namespace in which no segment exists yet and
// that no other test run shares: the children this process starts use the
// framework's own test isolation (with TALOS_SHM_NAMESPACE unset, ShmObjectName
// and LockDirectory take TEST_TMPDIR as the namespace), pointed at a new
// directory under this run's TEST_TMPDIR, which also holds their lock files.
// A pid cannot name it: Bazel's sandbox gives every test run its own PID
// namespace, where the pid repeats across concurrent runs, while /dev/shm is
// the host's.
class FreshShmNamespace {
 public:
  explicit FreshShmNamespace(const std::string& tag);
  ~FreshShmNamespace();
  FreshShmNamespace(const FreshShmNamespace&) = delete;
  FreshShmNamespace& operator=(const FreshShmNamespace&) = delete;
  FreshShmNamespace(FreshShmNamespace&&) = delete;
  FreshShmNamespace& operator=(FreshShmNamespace&&) = delete;

  // The namespace, for the two-argument ShmObjectName.
  const std::string& ns() const { return ns_; }

 private:
  static void Save(const char* name, std::optional<std::string>& previous);
  static void Restore(const char* name,
                      const std::optional<std::string>& previous);

  std::string ns_;
  std::optional<std::string> previous_namespace_;
  std::optional<std::string> previous_tmpdir_;
};

struct CapturedRun {
  int status;
  std::string out;
  std::string err;
};

CapturedRun RunInProcess(const std::string& args,
                         const detail::InstanceFactory& make);

}  // namespace talos::node_binary_test_support
