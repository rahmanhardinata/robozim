# Decisions

## D-001 — Runtime builds only `src/engine` + libccd (2026-11-08)
MuJoCo 4.0.0's runtime (`src/engine/*.c`, 3 small `.cc`) is built by `build.zig`.
The model compiler (`src/user`, `src/xml`, C++ with exceptions, qhull, tinyxml2…)
is NOT part of the runtime. XML -> MJB happens in a native tool; the runtime
loads MJB via `mj_loadModelBuffer` (engine_io.c), which checks the MuJoCo
version in the header, hence the pinned submodule.
- `libccd` is a second submodule (`third_party/libccd`, pinned to the commit
  MuJoCo uses, v2.1). Its CMake-generated `config.h` is replaced by
  `core/vendor_cfg/ccd/config.h` (`CCD_DOUBLE`). MuJoCo's emscripten CMake patch
  is irrelevant to the Zig build.

## D-002 — `mju_writeResource` stubbed (2026-11-08)
`mj_saveModel` (engine_io.c) references `mju_writeResource` from
`src/user/user_resource.cc`. The runtime never saves models, so
`core/src/stubs.zig` exports a stub that returns -1.

## D-003 — wasm32 target blocked, awaiting decision (2026-11-08)
Native (x86_64-windows) engine build: OK (`zig build proto` prints MuJoCo 4.0.0).
- `wasm32-freestanding`: 162 errors, no libc headers (assert.h, math.h,
  sys/stat.h, strings.h, ...). Needs a hand-written mini libc.
- `wasm32-wasi`: 10 errors, all in two areas:
  1. `engine_util_errmem.c:283` `#error` for thread-safe localtime
     (likely fixed with `-D_POSIX_C_SOURCE`).
  2. `engine_thread.cc` / `engine_global_table.h`: `std::thread` and
     `std::mutex` do not exist in WASI libc++ (single-threaded).
Not yet decided between: wasm32-wasi (+ small JS WASI shim), freestanding with a
custom libc, or Emscripten (forbidden without asking).
