#pragma once

// RAII guard that blocks every signal on the calling thread while it lives, so
// any background thread spawned inside its scope inherits a full signal mask
// and leaves process signal handling to the main thread. Restores the caller's
// previous signal mask on destruction, including when thread creation throws.

#include <pthread.h>
#include <signal.h>

namespace talos::process {

class SignalsBlocked {
 public:
  SignalsBlocked() {
    sigset_t all;
    sigfillset(&all);
    ::pthread_sigmask(SIG_SETMASK, &all, &previous_);
  }
  ~SignalsBlocked() { ::pthread_sigmask(SIG_SETMASK, &previous_, nullptr); }
  SignalsBlocked(const SignalsBlocked&) = delete;
  SignalsBlocked& operator=(const SignalsBlocked&) = delete;

 private:
  sigset_t previous_{};
};

}  // namespace talos::process
