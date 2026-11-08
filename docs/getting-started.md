# Getting started

Requirements: Zig 0.17.0, git, Python 3 (only to serve the web folder).

```sh
git clone --recurse-submodules <repo> && cd simbot   # MuJoCo + deps are submodules
zig build web                  # builds web/public/simbot.wasm + web/public/models/*.mjb
python -m http.server 8765 -d web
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
Native behaviour test: `zig build robottest && zig-out/bin/robottest`.

## Adding a model
1. Put `models/<name>.xml` (MJCF) in the repo.
2. Add `<name>` to the `models` list in `build.zig` and to `MODELS` in `web/src/main.js`.
3. `zig build web`.

MJB files only load with the exact MuJoCo version that wrote them; always rebuild
both together (`zig build web` does).

If the page says "404 Cannot locate document", another program owns that port (8080 is
commonly taken, e.g. by vendor software). Pick any free port: `python -m http.server <port> -d web`.
