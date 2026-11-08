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
