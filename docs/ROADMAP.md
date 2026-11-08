# Roadmap / parked work

## Parked: RL / Python path (decided 2026-11-08: "RL nanti")
Not started on purpose. When picked up:
- Build the native shared library (`simbot.dll` / `libsimbot.so`) from the SAME `api/api.zig`
  (rule 2: wasm and native export identical functions). Needs a `zig build native` step;
  the native engine build already works (`zig build proto`).
- Python side (`python/`): ctypes wrapper only, Gymnasium env, training scripts. No simulation
  logic in Python (see project rules).
- Prerequisite in the API: expose `ctrl`, `qpos`, `qvel`, sensor data and `nu`/`nq` (currently
  only geom poses are exported). Needs a real robot model first.
- Native build can use multithreading (the wasm stub in `core/src/wasm_thread.zig` is wasm-only),
  which matters for batch rollouts.
- Policy inference in browser/HIL (`core/src/policy/mlp.zig`, ONNX Runtime Web) comes after.

## Next (active)
1. Confirm the browser viewer renders correctly (WebGL part is unverified, see D-006).
2. Actuators + control in the API, then a real robot model (differential-drive base and/or
   2-DOF arm, like the archived prototype in `_legacy/`).
3. Mesh / heightfield geoms in the viewer.

## Later
- HIL protocol (`core/src/hil/protocol.zig`) and WebSerial passthrough.
- `zig build proto` currently names the link prototype; the planned `proto` step (firmware
  header generation) will need a different name.
