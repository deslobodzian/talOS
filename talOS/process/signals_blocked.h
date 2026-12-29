#pragma once

// RAII guard that blocks every signal on the calling thread while it lives, so
// any background thread spawned inside its scope inherits a full signal mask
// and leaves process signal handling to the main thread. Restores the caller's
// previous signal mask on destruction, including when thread creation throws.

#if !defined(_WIN32)
#include <pthread.h>
#include <signal.h>
#endif

namespace talos::process {

class SignalsBlocked {
 public:
#if defined(_WIN32)
  SignalsBlocked() = default;
  ~SignalsBlocked() = default;
#else
  SignalsBlocked() {
    sigset_t all;
    sigfillset(&all);
    ::pthread_sigmask(SIG_SETMASK, &all, &previous_);
  }
  ~SignalsBlocked() { ::pthread_sigmask(SIG_SETMASK, &previous_, nullptr); }
#endif
  SignalsBlocked(const SignalsBlocked&) = delete;
  SignalsBlocked& operator=(const SignalsBlocked&) = delete;

 private:
#if !defined(_WIN32)
  sigset_t previous_{};
#endif
};

}  // namespace talos::process
