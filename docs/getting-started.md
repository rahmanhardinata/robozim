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
Select **Robot arena** (default) in **Adegan**. `W/S` or the up/down arrows drive forward/back, `A/D` or the
left/right arrows turn. The panel on the right shows the 3 range sensors (front, left +45 deg,
right -45 deg; 6 m range); the same rays are drawn in the scene (green = far, red = near).
Select a controller with **Manual**, **Auto**, or **Logika**. `M` switches between Manual and Auto,
or returns from Logika to Manual.

- **Manual** - keyboard, as above.
- **Auto** - the robot patrols a 6-point route around the arena and avoids obstacles using its 3
  range sensors. **Click the floor** to send it to a point instead (amber marker = your goal,
  cyan = patrol point). The panel shows what it is doing (heading / avoiding / backing up / arrived).
  The autopilot runs inside the simulator core, not in JavaScript, at a fixed 20 Hz of simulated time.
- **Logika** - open the graph canvas and press **Jalankan logika** to use the default rule: turn left when
  the front sensor reads less than 30 cm, otherwise drive forward. Select **Jika jarak dekat** to edit the threshold.
  Drag a block by its title to move it. Drag an output (**Ya** or **Tidak**) onto an action's **Pemicu** input,
  or click the output and then the input. Press **Jalankan logika** again to apply edits. The running path lights up
  and the bottom dock shows the recent sensor trace, active threshold, branch, and motor action. The minimap and
  **Geser** tool help navigate a zoomed-in graph. Use **Reset**
  to compare different thresholds from the same starting pose or **Manual** to take over with the keyboard.

Limits: it is reactive (no map), so it can fail to reach a goal behind a U-shaped pocket of
obstacles or through a gap narrower than ~0.8 m. After 90 s it gives up on that goal and goes
back to patrolling.

## Maze
Select **Robot labirin**. The robot carries a ring of 8 ultrasonic sensors, one every
45 degrees (3 m range); the panel shows all 8 and their rays are drawn in the scene. Drive it with the
keyboard, or press **Auto** (or `M`) and it solves the maze by itself with the left-hand rule: at each
cell centre it reads the left / front / right walls, turns in place and drives exactly one cell.
It reaches the green exit tile in about 4-5 minutes of simulated time (use the **Kecepatan** slider).
The maze is generated: `python tools/gen_maze.py --size 7 --seed 25` rewrites `models/maze.xml`
(any `--size`, any `--seed`; dev tool, not part of `zig build`).

## Virtual hardware
The panel has two switches. **Sensor realistis**: the ultrasonic sensors behave like an HC-SR04 (a 15-degree cone,
about 5 mm of noise, readings in whole centimetres, nothing closer than 2 cm). **Gunakan odometri**: the
autopilot no longer reads the simulator's true position; it works it out from the wheel encoders, like a real
robot. That estimate drifts, and the panel shows how far off it is. In the maze the solver compensates by
re-aligning itself on the walls and counting cells. `zig build hwtest` measures the drift; `-Drealistic=true
-Dodometry=true` runs `mazetest`/`autotest` in these modes.

Native tests: `zig build robottest`, `zig build autotest`, `zig build mazetest` (then run
`zig-out/bin/<name>`). `zig build mazetest -Dmaze=<path relative to the repo>` tests another maze.

## New project (build your own scene)
Select **Rakit** and add shapes: **Kotak**, **Silinder**, **Bola**, or **Prisma** (a triangular prism). Select a shape
under **Objek proyek** or click an applied shape in the 3D view. In **Properti adegan**, you can edit its size,
position (x, y, z in metres), rotation and colour. Enable **Statis** for things that must stay put (a wall, a table,
a ramp). Press **Terapkan adegan** to compile the current draft and update the view. Drafts are saved in the browser,
including empty scenes. Compilation requires the local server, so start the viewer with `python tools/serve.py`
(`python -m http.server` can show the other models but cannot build a project). `zig build mjcompile` must have been run once.

## The arm
Select **Lengan 3-DOF**. Sliders move shoulder yaw, shoulder pitch and elbow, and close the gripper. Try:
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
