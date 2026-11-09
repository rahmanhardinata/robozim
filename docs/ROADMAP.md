> The agreed plan and the open decisions live in `docs/PLAN.md`. This file is the running status.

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
1. (done) Browser viewer confirmed rendering correctly.
2. (done) Mobile robot: differential drive + 3 range sensors, keyboard teleop, sensor HUD/beams.
   Still open: 2-DOF arm (deliberately left out of the first robot).
   (done) Autopilot: patrol + click-to-goal + avoidance, Manual/Auto toggle in the viewer.
   Open: a map-based planner (grid + A*) so the robot can leave U-shaped traps (see D-008).
   (done) Maze: 8-sensor ultrasonic ring + cell-by-cell left-hand solver (D-009), tested on 9 mazes.
   Open: a smarter solver (flood fill / mapping) that finds the SHORT way, not just any way.
   (done) Virtual hardware layer (D-010): HC-SR04-like sensors, encoders, odometry, PWM motors; the maze solver
   works by odometry + walls (7 of 9 mazes in the hardest mode).
   (done) 3-DOF arm + gripper (D-011) and a New-project builder with box/cylinder/sphere/prism (D-012).
   Open: HIL protocol on top of this layer; a solver that survives wheel slip on the longest mazes.
3. Mesh / heightfield geoms in the viewer.

## Later
- HIL protocol (`core/src/hil/protocol.zig`) and WebSerial passthrough.
- `zig build proto` currently names the link prototype; the planned `proto` step (firmware
  header generation) will need a different name.
