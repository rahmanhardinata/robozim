# Getting started

Requirements: Zig 0.17.0, git, Python 3 (only to serve the web folder).

```sh
git clone --recurse-submodules <repo> && cd simbot   # MuJoCo + deps are submodules
zig build web                  # builds web/public/simbot.wasm + web/public/models/*.mjb
python tools/serve.py 8765
# open http://localhost:8765
```

`zig build web` = `zig build wasm` + `zig build mjb`. The first build compiles all of
MuJoCo and takes a few minutes; later builds are cached.

Other steps: `zig build mjcompile` (XML -> MJB tool), `zig build simtest` (native physics
check; run `zig-out/bin/simtest`), `zig build proto`.

## Driving the robot
Select **Mobile robot** (default). `W/S` or the up/down arrows drive forward/back, `A/D` or the
left/right arrows turn. The panel on the right shows the 3 range sensors (front, left +45 deg,
right -45 deg; 6 m range); the same rays are drawn in the scene (green = far, red = near).
Two ways to control it (toggle with the **Manual / Auto** buttons or the `M` key):

- **Manual** - keyboard, as above.
- **Auto** - the robot patrols a 6-point route around the arena and avoids obstacles using its 3
  range sensors. **Click the floor** to send it to a point instead (amber marker = your goal,
  cyan = patrol point). The panel shows what it is doing (heading / avoiding / backing up / arrived).
  The autopilot runs inside the simulator core, not in JavaScript, at a fixed 20 Hz of simulated time.

Limits: it is reactive (no map), so it can fail to reach a goal behind a U-shaped pocket of
obstacles or through a gap narrower than ~0.8 m. After 90 s it gives up on that goal and goes
back to patrolling.

## Maze
Select **Maze (8 ultrasonic sensors)**. The robot carries a ring of 8 ultrasonic sensors, one every
45 degrees (3 m range); the panel shows all 8 and their rays are drawn in the scene. Drive it with the
keyboard, or press **Auto** (or `M`) and it solves the maze by itself with the left-hand rule: at each
cell centre it reads the left / front / right walls, turns in place and drives exactly one cell.
It reaches the green exit tile in about 4-5 minutes of simulated time (use the Speed slider).
The maze is generated: `python tools/gen_maze.py --size 7 --seed 25` rewrites `models/maze.xml`
(any `--size`, any `--seed`; dev tool, not part of `zig build`).

## Virtual hardware
The panel has two switches. **Realistic sensors**: the ultrasonic sensors behave like an HC-SR04 (a 15-degree cone,
about 5 mm of noise, readings in whole centimetres, nothing closer than 2 cm). **Navigate by odometry**: the
autopilot no longer reads the simulator's true position; it works it out from the wheel encoders, like a real
robot. That estimate drifts, and the panel shows how far off it is. In the maze the solver compensates by
re-aligning itself on the walls and counting cells. `zig build hwtest` measures the drift; `-Drealistic=true
-Dodometry=true` runs `mazetest`/`autotest` in these modes.

Native tests: `zig build robottest`, `zig build autotest`, `zig build mazetest` (then run
`zig-out/bin/<name>`). `zig build mazetest -Dmaze=<path relative to the repo>` tests another maze.

## New project (build your own scene)
Select **New project** and add shapes: **Box, Cylinder, Sphere, Triangle** (a triangular prism). Each shape has a size,
a position (x, y, z in metres), a turn angle and a colour; tick **fixed** for things that must stay put (a wall, a
table, a ramp), leave it unticked for things that fall and can be pushed. Press **Build & run**. Your shapes are
remembered in the browser. This needs the compile server, so start the viewer with `python tools/serve.py`
(`python -m http.server` can show the other models but cannot build a project). `zig build mjcompile` must have been run once.

## The arm
Select **3-DOF arm + gripper**. Sliders move shoulder yaw, shoulder pitch and elbow, and close the gripper. Try:
open the gripper, lower the hand over the box (shoulder about -37 deg, elbow about 39 deg puts the pads around it),
close the gripper, raise, turn the shoulder yaw by about 50 deg, lower, open. `zig build armtest` does it automatically.

## Adding a model
1. Put `models/<name>.xml` (MJCF) in the repo.
2. Add `<name>` to the `models` list in `build.zig` and to `MODELS` in `web/src/main.js`.
3. `zig build web`.

MJB files only load with the exact MuJoCo version that wrote them; always rebuild
both together (`zig build web` does).

If the page says "404 Cannot locate document", another program owns that port (8080 is
commonly taken, e.g. by vendor software). Pick any free port: `python tools/serve.py <port>`.
