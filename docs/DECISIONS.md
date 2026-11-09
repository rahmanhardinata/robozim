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

## D-004 — wasm32-wasi chosen for the browser build (2026-11-08)
User picked option 1 of D-003. Workarounds, all outside `third_party/`:
- `-D_POSIX_C_SOURCE=200809L` for wasi: enables `localtime_r` in engine_util_errmem.c.
- `engine_thread.cc` is NOT built on wasi; `core/src/wasm_thread.zig` exports
  `mju_threadpool` (no-op), `mju_numThread` (returns 1, as the original does without
  a pool) and `mju_dispatch` (runs tasks in order on the caller, as the original does
  with no pool or ntask < 2). Cost: no multithreaded collision/solver in the browser.
- `engine_plugin.cc` IS built, with `core/wasm_shim/no_threads_mutex.h` force-included
  to supply a no-op `std::mutex` (WASI libc++ has no threads; module is single-threaded).
- The browser needs a small JS WASI shim (fd_write, clock_time_get, random_get,
  proc_exit, environ_*). No simulation logic goes in JS.
Verified: `zig build proto -Dtarget=wasm32-wasi` links; running the .wasm under
wasmtime prints `mujoco version: 4000000 (4.0.0)`.

## D-005 — mjcompile (XML -> MJB) and its dependencies (2026-11-08)
`tools/mjcompile` is a native tool that builds MuJoCo's full model compiler
(src/user, src/xml, mesh decoders in plugin/) with Zig. Its third-party deps are
submodules pinned to the exact commits MuJoCo's cmake/MujocoDependencies.cmake uses:
tinyxml2, tinyobjloader, qhull, lodepng, MarchingCubeCpp (+ libccd, see D-001).
Notes:
- Everything is compiled straight into the executable (not a static lib) because the
  stl/obj/gmsh decoders self-register from static initialisers (`mjPLUGIN_LIB_INIT`)
  and a linker would drop unreferenced archive members.
- `tiny_obj_loader.cc` is not compiled; `obj_decoder.cc` gets
  `-DTINYOBJLOADER_IMPLEMENTATION` instead (as in MuJoCo's own CMake).
- mjcompile always targets the host, even with `-Dtarget=wasm32-wasi`.
- `main` is `pub export fn main` (C-style) to avoid std.Io API churn in Zig 0.17.
- mjcompile is silent on success: the Zig build runner prints "failed command" for any
  stderr output of a run step, even with exit code 0 (fixed 2026-11-08).

Verified (`tools/sim_test.zig`, same source on both targets): a box dropped from
z=1.0 m for 1000 steps (dt=0.002) rests at z=0.0999 (expected 0.1).
- native:      `zig build simtest` -> OK
- wasm32-wasi: `zig build simtest -Dtarget=wasm32-wasi` run under wasmtime -> identical output

## D-006 — Web build: reactor wasm + JS WASI shim (2026-11-08)
- `api/api.zig` is the C ABI. The wasm is a WASI *reactor* (`wasi_exec_model = .reactor`,
  `rdynamic`, no entry); JS calls `_initialize` once, then the `simbot_*` exports.
- Always built `ReleaseFast` + `strip` (1.2 MB; 5.8 MB with DWARF, debug build is worse).
- `web/src/wasi.js` implements exactly the 13 WASI imports the module has (checked via
  `Module.imports`). No filesystem; `fd_write` 1/2 go to the console.
- Models are fetched as MJB and passed in via `simbot_alloc` + `simbot_load`.
- Three.js r160 is vendored in `web/public/vendor` (single-file build, MIT) and wired with an
  import map, so the viewer works offline and cannot drift.
- `web/public/simbot.wasm` and `web/public/models/` are build outputs (gitignored).
- Z-up everywhere (`Object3D.DEFAULT_UP = (0,0,1)`), same frame as MuJoCo: no conversion.
- Not drawn yet: mesh and heightfield geoms.

Verification done without a browser (none available in the dev environment): the real
`wasi.js` + `simbot.js` ran against the real `simbot.wasm` inside V8 (mini-racer),
stepping both models; resting heights matched geometry (box .100, sphere .120, capsule
.070, cylinder .090). Rendering was then confirmed by the user's screenshots (Chrome,
2026-11-08): all four primitives drawn and at rest on the floor.
Learned from them: the viewer reads colours from the geom (geom_rgba), NOT from MJCF
`<material>`, so set `rgba` on geoms; orbit is clamped above the floor (maxPolarAngle).

## D-007 — mobile_robot model: lessons that are easy to get wrong (2026-11-08)
Verified by `zig build robottest` (native, through `core`): initial front range 1.090 m
(geometry says 1.09), straight drive dx=0.96 with y/yaw drift 0.000, in-place spin moves
0.000 m, robot stops at the box, sensor reads 0.010 m when touching.
- `integrator="implicitfast"` is REQUIRED: with the default Euler, `velocity` actuators on light
  wheels (inertia ~2.5e-4, dt=0.002) chatter (wheel speed 4 -> 16 -> -5 rad/s, robot spins).
- Casters need `priority="1"`: MuJoCo combines two geoms' friction with max(), so a "frictionless"
  caster on a friction-1 floor still drags (robot reached 0.27 m in 2 s instead of ~1 m).
- Range-sensor sites must start INSIDE the chassis (front face x=0.17, site x=0.16). A ray that
  starts inside an obstacle returns the distance to its far side (0.7 m reported while touching).
  Own-body geoms are excluded from rangefinder rays, so starting inside the chassis is safe.
- rangefinder with `cutoff=6` reports 6.0 (not -1) when nothing is hit.
- Robot parameters (wheel_radius, track_width, range_max) are `<custom><numeric>` entries read
  by `core/src/actuators.zig`; v/omega -> wheel speed mapping lives in Zig, not JS/Python.

## D-008 — Autopilot lives in core (Zig), not JS/Python (2026-11-08)
`core/src/autopilot.zig`: pure `update(pose, 3 ranges) -> (v, omega)`; `Sim` runs it every 25
physics steps (20 Hz of SIMULATED time, so behaviour is deterministic and identical in the
browser, native and later Python). States: goto / avoid / backup / arrived. Ported from the
archived prototype's waypoint navigator + avoidance state machine (click-to-goal + patrol).
Verified by `zig build test` (unit) and `zig build autotest` (real robot, real arena).
Findings that matter:
- The archived patrol route was unreachable: (-1.5,1.5) is inside the reactor, (-1.5,-1.5) inside
  the blue crate. New route (models/mobile_robot.xml, `<numeric name="patrol">`) is validated.
- An obstacle only blocks if it is nearer than the goal. Without that, a goal parked beside the
  partition was never reached (robot circled at 0.35 m while the side sensor read 0.32 m).
- KNOWN LIMITATION: reactive, no map, no memory -> cannot leave U-shaped traps or thread gaps
  narrower than ~0.8 m. Goal (-3.8, 0) (behind the reactor/barricade/crate pocket) is abandoned by
  the 90 s waypoint timeout and patrol resumes. Fix would be a planner on the model's static geoms
  (grid + A*) or a bug-algorithm with wall-following memory.
- My first autotest criterion compared `skipped` with itself and reported two failed goals as
  REACHED; the position check (< 0.3 m from the goal) is what makes the test honest.

## D-009 — Maze + 8-sensor ultrasonic ring + cell-by-cell solver (2026-11-08)
`models/maze.xml` is GENERATED by `tools/gen_maze.py` (dev tool, not part of `zig build`): a 7x7 perfect
maze (seed 25, 1 m cells, 0.9 m corridors, 32-cell solution, 9 dead ends) with walls merged into 26 boxes.
The robot is taken verbatim from `models/mobile_robot.xml`; the 3 arena sensors become part of a ring of 8
ultrasonic sensors (one every 45 degrees, 3 m range). A LIDAR was considered and dropped (user's call).
Autopilot: `core/src/wallfollow.zig`, selected by `<numeric name="autopilot_kind" data="1"/>`.
Verified by `zig build mazetest [-Dmaze=<relative path>]` on 9 different mazes (5x5, 7x7, 9x9):
all solved, 0% of ticks touching a wall.
What did NOT work, and why (so nobody repeats it):
- Detecting openings while driving (left-hand rule on the move). Five successive fixes each exposed the
  next corner case: (1) an opening beside a wall ahead hides the 45-degree ray; (2) the corridor just
  left reads as a new opening; (3) a wall-angle estimate from fl-bl flips 0.2 <-> 2 m near corners;
  (4) chasing a missing left wall tilted the robot 16 degrees, and a tilted side ray clips the far wall
  of a side passage (reads 0.6 m where nothing is); (5) re-arm distance vs. cell size. The root cause was
  deciding from moving, tilted, mid-transition readings.
- What works: decide ONLY at a cell centre, standing still (left / front / right with a 0.7 m threshold:
  walls read 0.29-0.34 m, openings > 1 m), turn in place to an exact multiple of 90 degrees, drive exactly
  one cell by pose distance, centre with the side sensors. Micromouse-style.
- Assumes a grid maze with known cell pitch (`maze_size` numeric) and a perfect pose (as everywhere here).
- Testing trap: `-Dmaze=<absolute path>` makes `zig build` fail and the OLD exe then keeps running, giving
  identical "passing" results for every maze. Use relative paths, delete the exe first, check the exit code.
Browser check (V8 with the real simbot.js, `-u` unbuffered output): maze solved in 261.8 s with 32 turns,
identical to the native run, so wasm and native are deterministic copies of each other.

## D-010 — Virtual hardware layer (core/src/hardware.zig) (2026-11-09)
What an Arduino would see, not what physics knows. Two profiles: `ideal` (bit-identical to the old behaviour:
robottest, autotest and mazetest give the same numbers as before) and `realistic`.
- Ultrasonic (HC-SR04-like): 5-ray cone of +-15 degrees computed in Zig with `mj_multiRay` at 20 Hz (not the
  MuJoCo rangefinder, which is evaluated every physics step), nearest echo wins, 2 cm minimum, 5 mm noise
  (3 mm + 0.2 %), 1 cm steps, "no echo" = exactly max range. Seeded generator: runs are reproducible.
  Cone check: robot beside the red box, ideal ray flies past (4.34 m), realistic cone sees its corner (1.13 m).
- Encoders (360 ticks/rev) + odometry (dead reckoning). Motor: PWM -255..255 with a 12 % dead band.
- Measured on the real robot: odometry drifts ~3 % of distance and ~7 % of rotation (wheel slip), with the
  occasional hard slip (one 90-degree turn read +65 degrees off). `zig build hwtest`.
- Realistic sensors + true pose: maze solved on 9/9 mazes (0 % wall contact), arena patrol 12/12 and all
  click goals (even the old "known limitation" one, thanks to the cone seeing around the pocket's mouth).
- Realistic sensors + ODOMETRY pose: at first the maze was NOT solved (the solver assumed a perfect pose: it spins to
  exact multiples of 90 degrees and drives one cell by pose distance, so 7 % yaw error per turn left it crooked).
  Fixed with what real micromouse robots do, switched on only when navigating by odometry (`wall_align`, so the
  ideal results stay bit-identical: 261.8 s / 32 turns):
    1. yaw re-synced from the walls: side pair (front-left, rear-left + the 90-degree sensor) must be COLLINEAR
       (3 cm), else it hit a door jamb; a wall straight ahead (dead end) is used when the sides give nothing;
    2. the exit is recognised by CELLS COUNTED (exact headings x exact one-cell drives), not by the drifting pose;
    3. stop when the front reading is <= 0.8 m and says so, otherwise by distance (path length, frame-independent).
  Result (truth-checked, 0 % wall contact): odometry + ideal sensors 250.8 s, odometry + realistic 250.5 s on the
  7x7 maze; on 9 mazes in the hardest mode (odometry + realistic) 7 of 9 solved (all 5x5, 4 of 5 7x7, 1 of 2 9x9).
  The 2 failures (7x7 seed 42, 9x9 seed 8) are the longest ones: more turns = more wheel-slip events nothing corrects.
- Things that cost time, so nobody repeats them:
  * A tilt tolerance on the wall angle (20 degrees) made the robot unable to recover from a 31-degree slip: it
    never corrected again and drifted to 90 degrees. The collinearity check already rejects spurious pairs.
  * With a cone sensor the diagonal echo comes from the ray nearest the wall's normal, so the geometry must use
    45 + 15 = 60 degrees for side walls and 45 - 15 = 30 degrees for a wall ahead; with plain 45 degrees the
    collinearity check (correctly) rejects everything and the yaw is never re-synced.
  * "Wall ahead" is not decidable from a distance threshold at the start of a drive: the cone's edge ray hits the
    side walls 1.2-1.8 m ahead and looks like an end wall. Stop only on a CLOSE front reading (<= 0.8 m).
  * `mazetest` must judge the TRUE position: with odometry the robot reported "solved" 6 m from the exit.
- Pitfalls hit while building it: Zig only type-checks functions that are called, so the unit tests passed while
  `mj_multiRay` still had a wrong argument type (needs `true`, not `1`); odometry test first drove the robot into
  the red box (wheels spin, odometry reports 3 m); `place()` must re-anchor encoders and odometry after a teleport.
Browser check of the hardware layer (V8 + the real simbot.js): ideal vs realistic readings differ and the realistic ones
are whole centimetres; odometry + realistic solves the maze with the TRUE position 0.23 m from the exit while the raw
odometry position is 9.6 m off (its frame rotates with the unbounded yaw drift; the solver only needs the heading from
the walls and cell counts). Native vs wasm with the same call sequence: 32 turns both, 250.5 s vs 251.2 s. NOT
bit-identical (the ideal profile still is): the noise generator and cone rays use sin/cos/log, whose last digits differ
between the wasm and native math libraries, and contact physics amplifies that. Same behaviour, not the same trace.

## D-011 — 3-DOF arm + gripper (models/arm.xml) (2026-11-10)
Shoulder yaw, shoulder pitch, elbow pitch (position servos) and a 2-finger parallel gripper that hangs down from the
forearm (one actuator, the right finger mirrors the left through an equality constraint). Picks a 6 cm box off a table
and puts it on a mark. `zig build armtest` scripts the whole task with analytic inverse kinematics and judges by where
the box REALLY ends up: lifted 0.153 m, set down 4 mm from the mark at its exact resting height.
Same sequence driven from the browser's API inside wasm (V8): box rises 0.154 m (native 0.153).
Lessons:
- First run: the shoulder stalled at -0.29 rad although -0.65 was commanded, so the fingers closed in mid-air. The
  upper arm (a capsule, radius 3 cm) was resting on the top edge of the support column, 5 cm below the shoulder axis.
  Geometry, not control: the column now stops 12 cm below the axis. Compare actual vs wanted joint angles FIRST.
- Grasping recipe that worked without tuning: `cone="elliptic" impratio="10"`, pad friction 2 / box friction 1.5,
  `implicitfast`, a closure target beyond the box width (squeeze capped by `forcerange`), `kv` on every servo.
- With 3 DOF (yaw + 2 pitch) the gripper's tilt is fixed by where the hand is (tilt = shoulder + elbow angle). A hand
  hanging perpendicular to the forearm is vertical only when the forearm is horizontal, which fixes the reach for a
  top-down grasp (here 0.54 m); other radii tilt it. A 4th joint (wrist pitch) would remove that limit.
- New generic API: simbot_nu / ctrl_ptr / actuator_name_ptr / actuator_range / actuator_length_ptr; the viewer builds a
  slider per actuator for any model that has actuators and no drivable robot.

## D-012 — "New project" builder and the compile server (2026-11-10)
Add box / cylinder / sphere / triangle (a right-angled triangular PRISM: a 2-D triangle cannot be a solid) in the
browser, then simulate them with MuJoCo. No CAD library.
Constraint that shaped it: MuJoCo's model COMPILER cannot run in wasm (C++ exceptions), only the runtime can. So the
browser writes MJCF text (`web/src/builder.js`), POSTs it to `tools/serve.py` (stdlib Python, localhost only), which runs
the native `mjcompile` and returns the MJB; the viewer then loads it like any other model. This is the first thing that
needs more than a static file server; `python -m http.server` still serves every other model.
Alternatives rejected: a pool of pre-compiled shapes whose sizes are patched at runtime (needs hand-recomputing
geom_rbound/aabb/mass/inertia for every type, and mesh sizes cannot be patched at all); compiling MuJoCo's compiler to
wasm32-wasi (see D-003/D-004).
- The prism is an inline `<mesh vertex=...>`; MuJoCo recentres it on its centre of mass, so the geom frame is the COM
  (the body's `pos` is the bounding-box centre; the geom is drawn at the COM, which is what you see).
- New C ABI to draw meshes: geom_dataid / mesh_info / mesh_vert / mesh_face. Mesh face indices are RELATIVE to the mesh
  (checked on the second mesh of a model, where a global index would have exposed itself).
- Verified end to end (V8 + the real builder.js + the real server): box, cylinder, sphere and prisms land at their exact
  resting heights; invalid input comes back as HTTP 400 with MuJoCo's own message; empty body 413.
- NOT verified: how the panel and the shapes LOOK in a browser (no browser here).
