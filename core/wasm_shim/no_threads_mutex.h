// Force-included (-include) when compiling MuJoCo's engine_plugin.cc for
// wasm32-wasi. WASI's libc++ is built without threads, so <mutex> declares no
// std::mutex. The module is single-threaded, so a no-op mutex is exact.
// See docs/DECISIONS.md D-004.
#pragma once
#include <mutex>
namespace std {
class mutex {
 public:
  constexpr mutex() noexcept = default;
  mutex(const mutex&) = delete;
  mutex& operator=(const mutex&) = delete;
  void lock() {}
  bool try_lock() { return true; }
  void unlock() {}
};
}  // namespace std
