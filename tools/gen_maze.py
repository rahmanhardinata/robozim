#!/usr/bin/env python3
"""Developer tool (NOT part of `zig build`): generate models/maze.xml.

    python tools/gen_maze.py [--size 7] [--seed 25] [--out models/maze.xml]

Builds a perfect maze (recursive backtracker, so every cell is reachable and there are no loops),
merges collinear wall segments into long boxes, and takes the robot STRAIGHT from
models/mobile_robot.xml so the two models cannot drift apart. It then completes the robot's
ultrasonic ring to 8 sensors, one every 45 degrees (the arena robot already has the front,
front-left and front-right ones), and shortens the range to 3 m.

The generated file is committed; re-run this only to change the maze.
"""
import argparse
import math
import random
import re
import sys
from collections import deque
from pathlib import Path

CELL = 1.0          # cell pitch, metres (corridor = CELL - WALL_T)
WALL_T = 0.10       # wall thickness
WALL_H = 0.30       # wall height (above the LIDAR plane at z = 0.12)
US_RANGE = 3.0      # ultrasonic range, metres (the arena robot uses 6)
# The 5 sensors the arena robot lacks: (name suffix, x, y, direction angle in degrees CCW from front).
# Mounted just inside the chassis outline (half size 0.17 x 0.12). Height rel. to base is 0.03
# (world z = 0.12) so the side rays pass over the wheels (their tops are at z = 0.10).
US_EXTRA = [
    ("left90", 0.0, 0.11, 90),
    ("right90", 0.0, -0.11, 270),
    ("rear", -0.16, 0.0, 180),
    ("rear_left", -0.15, 0.10, 135),
    ("rear_right", -0.15, -0.10, 225),
]
US_Z = 0.03

ROOT = Path(__file__).resolve().parent.parent


def make_maze(n, seed):
    """Recursive backtracker. Returns open[(i,j)] -> set of neighbour cells with no wall between."""
    rnd = random.Random(seed)
    opened = {(i, j): set() for i in range(n) for j in range(n)}
    seen = {(0, 0)}
    stack = [(0, 0)]
    while stack:
        i, j = stack[-1]
        nbrs = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if 0 <= i + di < n and 0 <= j + dj < n and (i + di, j + dj) not in seen]
        if not nbrs:
            stack.pop()
            continue
        nxt = rnd.choice(nbrs)
        opened[(i, j)].add(nxt)
        opened[nxt].add((i, j))
        seen.add(nxt)
        stack.append(nxt)
    return opened


def solve(opened, n):
    """BFS shortest path from (0,0) to (n-1,n-1): list of cells."""
    prev = {(0, 0): None}
    q = deque([(0, 0)])
    while q:
        c = q.popleft()
        if c == (n - 1, n - 1):
            break
        for nb in opened[c]:
            if nb not in prev:
                prev[nb] = c
                q.append(nb)
    path, c = [], (n - 1, n - 1)
    while c is not None:
        path.append(c)
        c = prev[c]
    return path[::-1]


def runs(flags):
    """[(start, length)] of maximal runs of True."""
    out, start = [], None
    for k, f in enumerate(flags + [False]):
        if f and start is None:
            start = k
        if not f and start is not None:
            out.append((start, k - start))
            start = None
    return out


def wall_boxes(opened, n):
    """Merged wall boxes as (cx, cy, hx, hy), maze centred on the origin."""
    half = n * CELL / 2
    boxes = []
    # Horizontal walls on grid line y = j (0..n): between cell (i, j-1) and (i, j).
    for j in range(n + 1):
        flags = []
        for i in range(n):
            if j == 0 or j == n:
                flags.append(True)                                 # outer wall
            else:
                flags.append((i, j) not in opened[(i, j - 1)])     # wall unless a passage exists
        for start, length in runs(flags):
            x0, x1 = start * CELL - half, (start + length) * CELL - half
            y = j * CELL - half
            boxes.append(((x0 + x1) / 2, y, (x1 - x0) / 2 + WALL_T / 2, WALL_T / 2))
    # Vertical walls on grid line x = i (0..n): between cell (i-1, j) and (i, j).
    for i in range(n + 1):
        flags = []
        for j in range(n):
            if i == 0 or i == n:
                flags.append(True)
            else:
                flags.append((i, j) not in opened[(i - 1, j)])
        for start, length in runs(flags):
            y0, y1 = start * CELL - half, (start + length) * CELL - half
            x = i * CELL - half
            boxes.append((x, (y0 + y1) / 2, WALL_T / 2, (y1 - y0) / 2 + WALL_T / 2))
    return boxes


def cell_center(c, n):
    return ((c[0] + 0.5) * CELL - n * CELL / 2, (c[1] + 0.5) * CELL - n * CELL / 2)


def extract_block(text, open_re, close_tag):
    """Text of the element starting at `open_re`, handling nesting of the same tag."""
    m = re.search(open_re, text)
    if not m:
        raise SystemExit(f"gen_maze: cannot find {open_re!r} in mobile_robot.xml")
    tag = close_tag[2:-1]
    depth, pos = 0, m.start()
    for t in re.finditer(rf"<{tag}\b|</{tag}>", text[m.start():]):
        depth += 1 if t.group(0).startswith("<" + tag) else -1
        if depth == 0:
            return text[m.start(): m.start() + t.end()]
    raise SystemExit(f"gen_maze: unbalanced <{tag}>")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", type=int, default=7)
    ap.add_argument("--seed", type=int, default=25)
    ap.add_argument("--out", default=str(ROOT / "models" / "maze.xml"))
    a = ap.parse_args()
    n = a.size

    opened = make_maze(n, a.seed)
    path = solve(opened, n)
    boxes = wall_boxes(opened, n)
    sx, sy = cell_center((0, 0), n)
    ex, ey = cell_center((n - 1, n - 1), n)
    # Start facing the first step of the solution so the robot does not start staring at a wall.
    nx, ny = cell_center(path[1], n)
    yaw = math.degrees(math.atan2(ny - sy, nx - sx))

    src = (ROOT / "models" / "mobile_robot.xml").read_text(encoding="utf-8")
    base = extract_block(src, r'<body name="base"', "</body>")
    actuator = extract_block(src, r"<actuator>", "</actuator>")
    sensor = extract_block(src, r"<sensor>", "</sensor>")

    # Robot pose in the first cell (pos z stays 0.09 like in the arena model).
    base = re.sub(r'<body name="base" pos="[^"]*"',
                  f'<body name="base" pos="{sx:.3f} {sy:.3f} 0.09" euler="0 0 {yaw:.1f}"', base, count=1)

    # Ultrasonic ring: add the 5 missing sensors (sites on the base body + one rangefinder each).
    sites = []
    for name, x, y, ang in US_EXTRA:
        th = math.radians(ang)
        sites.append(f'      <site name="site_{name}" pos="{x:g} {y:g} {US_Z:g}" zaxis="{math.cos(th):.4f} {math.sin(th):.4f} 0" size="0.01" rgba="1 0.3 0.3 1"/>')
    NL = chr(10)  # newline (kept out of string literals so no escape can be mangled)
    extra_sites = (
        "      <!-- Rest of the ultrasonic ring (the front / front-left / front-right sites are above) -->"
        + NL + NL.join(sites) + NL
    )
    k = base.rindex("</body>")                       # closing tag of base
    base = base[:k].rstrip() + NL + NL + extra_sites + "    " + base[k:]

    extra_sensors = NL.join(
        f'    <rangefinder name="range_{name}" site="site_{name}" cutoff="{US_RANGE:g}"/>' for name, *_ in US_EXTRA)
    sensor = sensor.replace('cutoff="6"', f'cutoff="{US_RANGE:g}"')            # shorten the 3 existing ones
    sensor = sensor.replace(
        "</sensor>",
        NL + "    <!-- 5 more ultrasonic sensors: with the 3 above they form a ring, one every 45 degrees -->"
        + NL + extra_sensors + NL + "  </sensor>")

    geoms = []
    for k, (cx, cy, hx, hy) in enumerate(boxes):
        geoms.append(f'    <geom name="wall_{k}" type="box" pos="{cx:.3f} {cy:.3f} {WALL_H / 2:.3f}" size="{hx:.3f} {hy:.3f} {WALL_H / 2:.3f}" rgba="0.55 0.6 0.68 1"/>')
    half = n * CELL / 2

    xml = f'''<mujoco model="maze">
  <!-- GENERATED by tools/gen_maze.py (size={n}, seed={a.seed}); do not edit by hand.
       Robot, actuators and the 3 range sensors are copied from models/mobile_robot.xml. -->
  <compiler angle="degree"/>
  <!-- implicitfast is required for the velocity-servo wheels (see docs/DECISIONS.md D-007). -->
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>

  <default>
    <geom friction="1 0.005 0.0001"/>
  </default>

  <custom>
    <numeric name="wheel_radius" data="0.05"/>
    <numeric name="track_width" data="0.28"/>
    <numeric name="range_max" data="{US_RANGE:g}"/>
    <!-- Maze: which controller the autopilot uses (1 = wall follower), and where the exit is. -->
    <numeric name="autopilot_kind" data="1"/>
    <numeric name="maze_exit" data="{ex:.3f} {ey:.3f}"/>
    <numeric name="maze_size" data="{n} {CELL:g}"/>
  </custom>

  <worldbody>
    <geom name="floor" type="plane" size="{half + 0.5:g} {half + 0.5:g} 0.1" rgba="0.2 0.23 0.29 1"/>
    <!-- Exit marker: visual only (no collisions) -->
    <geom name="exit_marker" type="box" pos="{ex:.3f} {ey:.3f} 0.004" size="0.4 0.4 0.004" contype="0" conaffinity="0" rgba="0.2 0.85 0.45 1"/>
    <geom name="start_marker" type="box" pos="{sx:.3f} {sy:.3f} 0.004" size="0.4 0.4 0.004" contype="0" conaffinity="0" rgba="0.3 0.55 0.95 1"/>
{chr(10).join(geoms)}

    {base}
  </worldbody>

  {actuator}

  {sensor}
</mujoco>
'''
    Path(a.out).write_text(xml, encoding="utf-8", newline="\n")
    print(f"wrote {a.out}: {n}x{n} maze, {len(boxes)} wall boxes, shortest solution {len(path) - 1} cells, "
          f"start ({sx:.1f},{sy:.1f}) yaw {yaw:.0f} deg, exit ({ex:.1f},{ey:.1f})")


if __name__ == "__main__":
    sys.exit(main())
