# Getting started

Requirements: Zig 0.17.0, git, Python 3 (only to serve the web folder).

```sh
git clone --recurse-submodules <repo> && cd simbot   # MuJoCo + deps are submodules
zig build web                  # builds web/public/simbot.wasm + web/public/models/*.mjb
python -m http.server 8080 -d web
# open http://localhost:8080
```

`zig build web` = `zig build wasm` + `zig build mjb`. The first build compiles all of
MuJoCo and takes a few minutes; later builds are cached.

Other steps: `zig build mjcompile` (XML -> MJB tool), `zig build simtest` (native physics
check; run `zig-out/bin/simtest`), `zig build proto`.

## Adding a model
1. Put `models/<name>.xml` (MJCF) in the repo.
2. Add `<name>` to the `models` list in `build.zig` and to `MODELS` in `web/src/main.js`.
3. `zig build web`.

MJB files only load with the exact MuJoCo version that wrote them; always rebuild
both together (`zig build web` does).
