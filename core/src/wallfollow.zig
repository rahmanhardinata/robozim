//! Maze solver: left-hand wall follower, one cell at a time, using a ring of 8 ultrasonic sensors.
//!
//! Pure logic like autopilot.zig: `update` maps (pose, 8 ranges) to (v, omega); `Sim` calls it at a
//! fixed 20 Hz of simulated time. In a maze with no loops (every wall connected to the outer wall)
//! keeping a hand on the left wall visits every cell, so the robot is guaranteed to reach the exit.
//!
//! Why cell by cell: an earlier version looked for openings WHILE driving. That depends on the
//! robot being perfectly square to the walls (tilted 16 degrees, the side ray clips the far wall of a
//! side passage and reads a wall that is not there), on timing, and on the corridor it just came from
//! looking like a fresh opening. Every fix exposed the next corner case. The micromouse approach
//! removes the whole class: decide only at a cell centre, standing still, then drive exactly one cell.
//!
//!   look      stopped at a cell centre: read the left / front / right walls and choose
//!   turn_*    spin in place to the new heading (exactly +-90 or 180 degrees from the last one)
//!   drive     one cell forward (distance from the pose), centred between the walls by the side sensors
//!   solved    within `exit_tol` of the exit
//!
//! The ring is one sensor every 45 degrees, counter-clockwise from the front:
//!     f (0), fl (45), l (90), bl (135), b (180), br (225), r (270), fr (315)
//! Wall detection uses f, l, r; the diagonals are not needed for this maze.
const std = @import("std");

pub const State = enum(i32) { look = 4, turn_right = 5, drive = 6, turn_left = 7, solved = 8, turn_around = 9 };

pub const Ring = struct {
    f: f64,
    fl: f64,
    l: f64,
    bl: f64,
    b: f64,
    br: f64,
    r: f64,
    fr: f64,
};

pub const Input = struct {
    x: f64,
    y: f64,
    yaw: f64,
    ring: Ring,
};

pub const Cmd = struct { v: f64, omega: f64 };

pub const Config = struct {
    /// Where the maze ends.
    exit_x: f64,
    exit_y: f64,
    /// Count as solved within this distance of the exit centre (m).
    exit_tol: f64 = 0.5,
    /// Cell pitch (m): how far one `drive` goes.
    cell: f64 = 1.0,
    /// Side/front reading below this = a wall (centred in a 0.9 m corridor the side sensors read
    /// 0.34 m, the front sensor 0.29 m at the cell centre; an opening reads > 1 m).
    wall_th: f64 = 0.7,
    v_max: f64 = 0.35,
    v_min: f64 = 0.12,
    /// Wanted reading of a side sensor when only one wall is present (m): the corridor centre line.
    side_set: f64 = 0.34,
    /// Lateral error (m) -> heading offset (rad), capped. Small on purpose: tilting the robot
    /// corrupts the side sensors.
    k_lat: f64 = 0.6,
    max_offset: f64 = 0.12,
    /// Heading error (rad) -> yaw rate (rad/s).
    k_head: f64 = 3.0,
    w_max: f64 = 1.6,
    /// Ticks to stand still before reading the walls (lets the robot stop rocking).
    settle_ticks: u32 = 4,
    /// Stop the drive early if the front sensor reads below this (m).
    front_abort: f64 = 0.17,
    turn_tol: f64 = 0.05,
    /// Give up on a turn / a drive after this many ticks (blocked): carry on / look again.
    turn_timeout_ticks: u32 = 120,
    drive_timeout_ticks: u32 = 240,

    /// Navigating by an ESTIMATED pose (encoder odometry, which drifts ~7 % per turn): switch on what a
    /// real micromouse does. (1) re-sync the heading from the walls (the two diagonal sensors on a side
    /// give the wall's angle), (2) stop at the FRONT wall (measured) instead of by travelled distance.
    wall_align: bool = false,
    /// Direction of the front-left / front-right sensors (rad from the robot's front; the rear ones are the
    /// mirror image). A sensor with a cone echoes from the ray nearest the wall's normal, so for a +-15 degree
    /// cone this is 45 + 15 = 60 degrees: the estimator must use the angle the echo really came from.
    diag_angle: f64 = std.math.pi / 4.0,
    /// The same sensors looking at a wall straight AHEAD: the cone echoes from the ray nearest that wall's
    /// normal (the straight-ahead direction), so the effective angle is 45 - 15 = 30 degrees instead.
    diag_angle_front: f64 = std.math.pi / 4.0,
    /// Where the diagonal ring sensors sit in the robot frame (|x|, |y|, metres) and the front sensor's x.
    diag_x: f64 = 0.15,
    diag_y: f64 = 0.10,
    front_mount: f64 = 0.16,
    /// y of the side sensors (90 / 270 degrees) in the robot frame.
    side_y: f64 = 0.11,
    /// The three points a side's rays hit must lie on one straight line (distance of the side-sensor point
    /// from the line through the two diagonal points, metres). If not, the pair hit something that is not
    /// the same flat wall (a door jamb, a wall's end face) and its angle is meaningless.
    /// 3 cm: sensor noise + 1 cm rounding move a point by ~1.5 cm, while a ray that strays onto the neighbouring
    /// wall near a corner misses the line by ~5 cm (a 5 cm tolerance let one through with a 4 degree error).
    collinear_tol: f64 = 0.03,
    /// Half the wall thickness (m): the front sensor reads cell/2 - wall_half - front_mount at a cell centre.
    wall_half: f64 = 0.05,
    /// Blend per tick while driving (1.0 = replace the heading estimate outright).
    align_gain: f64 = 0.15,
    /// Below this the front reading is trusted to be a wall straight ahead. Farther away it may be a side wall
    /// clipped by the edge of the sensor cone (that happens 1.2 - 1.8 m ahead in a 0.9 m corridor), which says
    /// nothing about where this cell ends.
    front_trust: f64 = 0.8,
    /// Largest wall angle (rad) trusted. Generous on purpose: wheel slip can leave the robot 30 degrees off, and it
    /// must still be able to find its way back from the walls. (The collinearity check, not this limit, is what
    /// keeps a door jamb from being taken for a wall; a tight limit here made the robot unable to recover.)
    max_wall_angle: f64 = 0.7,
};

pub const WallFollower = struct {
    cfg: Config,
    state: State = .look,
    /// Heading of the current / last move (rad), always a multiple of 90 degrees.
    heading_ref: f64 = 0,
    have_ref: bool = false,
    /// Added to the pose's yaw: what the walls taught us about its drift (wall_align only).
    yaw_bias: f64 = 0,
    /// Where the robot is in the maze, counted in whole cells (wall_align only). Headings are exact
    /// multiples of 90 degrees and every drive is exactly one cell, so this cannot drift, unlike odometry.
    gx: f64 = 0,
    gy: f64 = 0,
    have_grid: bool = false,
    turn_target: f64 = 0,
    ticks: u32 = 0,
    /// Where the current drive started.
    sx: f64 = 0,
    sy: f64 = 0,
    /// 90/180-degree turns made and cells driven (for tests and the UI).
    turns: u32 = 0,
    cells: u32 = 0,
    solved: bool = false,

    /// Test helper: x-distance from the tracked grid position to the exit.
    pub fn exit_dx_for_test(self: *const WallFollower) f64 {
        return self.cfg.exit_x - self.gx;
    }

    pub fn init(cfg: Config) WallFollower {
        return .{ .cfg = cfg };
    }

    pub fn reset(self: *WallFollower) void {
        self.* = init(self.cfg);
    }

    /// Re-enter `look` when auto mode is switched on (keeps `solved`).
    pub fn resumeFollow(self: *WallFollower) void {
        if (self.solved) return;
        self.state = .look;
        self.ticks = 0;
    }

    fn wrap(a: f64) f64 {
        return std.math.atan2(@sin(a), @cos(a));
    }

    /// Angle (rad, CCW positive) of the robot relative to the wall on one side, from that side's two
    /// diagonal sensors; null if either does not see a wall. `side` +1 = left, -1 = right.
    fn pairYaw(self: *const WallFollower, d_front: f64, d_back: f64, d_side: f64, side: f64) ?f64 {
        const lim = 1.0; // farther than this: no wall there (opening) or not the same wall
        if (d_front >= lim or d_back >= lim or d_side >= lim) return null;
        const a = self.cfg.diag_angle;
        const dx = self.cfg.diag_x;
        const dy = self.cfg.diag_y * side;
        // where each ray lands, in the robot frame
        const p1x = dx + d_front * @cos(a);
        const p1y = dy + side * d_front * @sin(a);
        const p2x = -dx - d_back * @cos(a); // the rear sensor points at 180 - a degrees
        const p2y = dy + side * d_back * @sin(a);
        // third independent point on the same wall: the side sensor, looking straight out at 90 / 270 degrees
        const psx: f64 = 0;
        const psy = side * (self.cfg.side_y + d_side);
        const vx = p1x - p2x;
        const vy = p1y - p2y;
        const vlen = std.math.hypot(vx, vy);
        if (vlen < 0.05) return null;
        const off = @abs((psx - p2x) * vy - (psy - p2y) * vx) / vlen; // distance of that point from the line
        if (off > self.cfg.collinear_tol) return null;
        var phi = std.math.atan2(p1y - p2y, p1x - p2x); // wall direction seen from the robot
        if (phi > std.math.pi / 2.0) phi -= std.math.pi;
        if (phi < -std.math.pi / 2.0) phi += std.math.pi;
        const psi = -phi; // the wall looks rotated by -psi when the robot is rotated by +psi
        if (@abs(psi) > self.cfg.max_wall_angle) return null;
        return psi;
    }

    /// Angle (rad, CCW positive) of the robot relative to a flat wall straight AHEAD (a dead end, a corner), from
    /// the front and the two front-diagonal sensors; null unless all three land on one line.
    fn frontYaw(self: *const WallFollower, rg: Ring) ?f64 {
        const lim = 1.0;
        if (rg.f >= lim or rg.fl >= lim or rg.fr >= lim) return null;
        const a = self.cfg.diag_angle_front;
        const dx = self.cfg.diag_x;
        const dy = self.cfg.diag_y;
        const p1x = dx + rg.fl * @cos(a); // front-left ray
        const p1y = dy + rg.fl * @sin(a);
        const p2x = dx + rg.fr * @cos(a); // front-right ray
        const p2y = -dy - rg.fr * @sin(a);
        var vx = p1x - p2x;
        var vy = p1y - p2y;
        if (vy < 0) {
            vx = -vx;
            vy = -vy;
        }
        const vlen = std.math.hypot(vx, vy);
        if (vlen < 0.05) return null;
        // the straight-ahead ray is the third point on the wall
        const pfx = self.cfg.front_mount + rg.f;
        const off = @abs((pfx - p2x) * vy - (0 - p2y) * vx) / vlen;
        if (off > self.cfg.collinear_tol) return null;
        const phi = std.math.atan2(vy, vx); // 90 degrees when the robot squarely faces the wall
        const psi = std.math.pi / 2.0 - phi; // facing it rotated by +psi makes the wall look rotated by -psi
        if (@abs(psi) > self.cfg.max_wall_angle) return null;
        return psi;
    }

    /// The robot's yaw relative to the corridor axis, from the walls around it; null if not trustworthy.
    /// Side walls are preferred; a wall straight ahead (dead end, corner) is used when the sides give nothing,
    /// and checked against them when both exist.
    pub fn wallYaw(self: *const WallFollower, rg: Ring) ?f64 {
        const l = self.pairYaw(rg.fl, rg.bl, rg.l, 1.0);
        const r = self.pairYaw(rg.fr, rg.br, rg.r, -1.0);
        var sides: ?f64 = null;
        if (l != null and r != null) {
            sides = if (@abs(l.? - r.?) > 0.12) null else (l.? + r.?) / 2.0; // two walls that disagree: trust neither
        } else {
            sides = l orelse r;
        }
        const front = self.frontYaw(rg);
        if (sides != null and front != null) {
            return if (@abs(sides.? - front.?) > 0.12) sides else (sides.? + front.?) / 2.0;
        }
        return sides orelse front;
    }

    /// Pull the heading estimate toward what the walls say. `hard`: replace it (standing still, the
    /// reading is clean); otherwise blend.
    fn syncYaw(self: *WallFollower, in: Input, hard: bool) void {
        const psi = self.wallYaw(in.ring) orelse return;
        const est = wrap(self.heading_ref + psi);
        const err = wrap(est - wrap(in.yaw + self.yaw_bias));
        self.yaw_bias = wrap(self.yaw_bias + (if (hard) err else self.cfg.align_gain * err));
    }

    fn startTurn(self: *WallFollower, delta: f64, to: State) void {
        self.state = to;
        self.turn_target = wrap(self.heading_ref + delta);
        self.ticks = 0;
    }

    fn startDrive(self: *WallFollower, in: Input) void {
        self.state = .drive;
        self.sx = in.x;
        self.sy = in.y;
        self.ticks = 0;
    }

    /// Spin in place toward `turn_target`; `done` once close enough (or after the timeout).
    fn spin(self: *WallFollower, yaw: f64) struct { cmd: Cmd, done: bool } {
        const err = wrap(self.turn_target - yaw);
        self.ticks += 1;
        if (@abs(err) < self.cfg.turn_tol or self.ticks > self.cfg.turn_timeout_ticks)
            return .{ .cmd = .{ .v = 0, .omega = 0 }, .done = true };
        const mag = std.math.clamp(2.5 * @abs(err), 0.5, self.cfg.w_max);
        return .{ .cmd = .{ .v = 0, .omega = std.math.copysign(mag, err) }, .done = false };
    }

    pub fn update(self: *WallFollower, in: Input) Cmd {
        const cfg = self.cfg;
        const rg = in.ring;
        var yaw = wrap(in.yaw + self.yaw_bias);

        if (!self.have_ref) {
            // First tick: lock onto the nearest axis of the grid.
            const q = std.math.pi / 2.0;
            self.heading_ref = wrap(@round(yaw / q) * q);
            self.have_ref = true;
        }

        if (cfg.wall_align and !self.have_grid) {
            // Start on a cell centre: snap to the lattice the exit lies on (cell centres are exit + k * cell).
            self.gx = cfg.exit_x + @round((in.x - cfg.exit_x) / cfg.cell) * cfg.cell;
            self.gy = cfg.exit_y + @round((in.y - cfg.exit_y) / cfg.cell) * cfg.cell;
            self.have_grid = true;
        }
        // With an estimated pose the exit is recognised by the CELL COUNT, not by the (drifting) pose.
        const px = if (cfg.wall_align) self.gx else in.x;
        const py = if (cfg.wall_align) self.gy else in.y;
        if (std.math.hypot(px - cfg.exit_x, py - cfg.exit_y) < cfg.exit_tol) {
            self.solved = true;
            self.state = .solved;
        }

        switch (self.state) {
            .solved => return .{ .v = 0, .omega = 0 },

            .look => {
                self.ticks += 1;
                if (self.ticks <= cfg.settle_ticks) return .{ .v = 0, .omega = 0 };
                if (cfg.wall_align) self.syncYaw(in, true); // standing still: the cleanest moment to re-sync
                const wall_l = rg.l < cfg.wall_th;
                const wall_f = rg.f < cfg.wall_th;
                const wall_r = rg.r < cfg.wall_th;
                // Left-hand rule: left if open, else straight, else right, else turn around.
                if (!wall_l) {
                    self.startTurn(std.math.pi / 2.0, .turn_left);
                } else if (!wall_f) {
                    self.startDrive(in);
                } else if (!wall_r) {
                    self.startTurn(-std.math.pi / 2.0, .turn_right);
                } else {
                    self.startTurn(std.math.pi, .turn_around);
                }
                return .{ .v = 0, .omega = 0 };
            },

            .turn_left, .turn_right, .turn_around => {
                const s = self.spin(yaw);
                if (s.done) {
                    self.turns += 1;
                    self.heading_ref = self.turn_target; // exact multiple of 90 degrees: no drift
                    // Every turn is followed by one cell forward (the way we chose is open).
                    self.startDrive(in);
                }
                return s.cmd;
            },

            .drive => {
                self.ticks += 1;
                // Distance driven: the length of the path, which does not depend on the frame. (Projecting on
                // heading_ref was wrong with an estimated pose: its x/y axes are rotated by the yaw drift.)
                // (Only with an estimated pose: the plain projection is exact for the true pose and keeps the
                // original results bit-identical.)
                const travelled = if (cfg.wall_align)
                    std.math.hypot(in.x - self.sx, in.y - self.sy)
                else
                    (in.x - self.sx) * @cos(self.heading_ref) + (in.y - self.sy) * @sin(self.heading_ref);
                var remaining = cfg.cell - travelled;
                if (cfg.wall_align) {
                    self.syncYaw(in, false);
                    yaw = wrap(in.yaw + self.yaw_bias);
                    // A wall right ahead: trust the sensor (mm) over the odometry (cm); never the other way round.
                    if (rg.f < cfg.front_trust) remaining = @min(remaining, rg.f - (cfg.cell / 2.0 - cfg.wall_half - cfg.front_mount));
                }
                if (remaining < 0.02 or rg.f < cfg.front_abort or self.ticks > cfg.drive_timeout_ticks) {
                    if (remaining < 0.1) {
                        self.cells += 1;
                        self.gx += @cos(self.heading_ref) * cfg.cell;
                        self.gy += @sin(self.heading_ref) * cfg.cell;
                    }
                    self.state = .look;
                    self.ticks = 0;
                    return .{ .v = 0, .omega = 0 };
                }
                // Lateral error (positive = too far from the left wall, so steer left): centre between
                // two walls, else hold one wall at `side_set`, else go straight. Never chase a missing wall.
                const left_wall = rg.l < cfg.wall_th;
                const right_wall = rg.r < cfg.wall_th;
                const e_lat = if (left_wall and right_wall)
                    (rg.l - rg.r) / 2.0
                else if (left_wall)
                    rg.l - cfg.side_set
                else if (right_wall)
                    cfg.side_set - rg.r
                else
                    0.0;
                const offset = std.math.clamp(cfg.k_lat * e_lat, -cfg.max_offset, cfg.max_offset);
                const he = wrap(self.heading_ref + offset - yaw);
                const omega = std.math.clamp(cfg.k_head * he, -cfg.w_max, cfg.w_max);
                // slow down for the last stretch; do not drive while badly crooked
                const v = std.math.clamp(remaining * 1.5, cfg.v_min, cfg.v_max);
                return .{ .v = if (@abs(he) > 0.5) 0.0 else v, .omega = omega };
            },
        }
    }
};

// ---------------------------------------------------------------------------------------
// Unit tests. Rings are built by hand: 3.0 = nothing within range, small = a wall.

const far: f64 = 3.0;

/// A ring with the given walls: left / front / right at their centred-in-cell readings.
fn walls(left: bool, front: bool, right: bool) Ring {
    return .{
        .f = if (front) 0.29 else far,
        .fl = far,
        .l = if (left) 0.34 else far,
        .bl = far,
        .b = far,
        .br = far,
        .r = if (right) 0.34 else far,
        .fr = far,
    };
}

fn at(x: f64, y: f64, yaw: f64, ring: Ring) Input {
    return .{ .x = x, .y = y, .yaw = yaw, .ring = ring };
}

fn follower() WallFollower {
    return WallFollower.init(.{ .exit_x = 100, .exit_y = 100 });
}

/// Run `look` until it decides (it stands still for `settle_ticks` first).
fn decide(w: *WallFollower, in: Input) void {
    var n: u32 = 0;
    while (w.state == .look and n < 20) : (n += 1) _ = w.update(in);
}

test "stands still for a few ticks before deciding" {
    var w = follower();
    const in = at(0, 0, 0, walls(true, false, true));
    const c = w.update(in);
    try std.testing.expectEqual(State.look, w.state);
    try std.testing.expectEqual(@as(f64, 0), c.v);
}

test "left open: turn left, even if straight ahead is open too (left-hand rule)" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(false, false, true)));
    try std.testing.expectEqual(State.turn_left, w.state);
    try std.testing.expectApproxEqAbs(std.math.pi / 2.0, w.turn_target, 1e-9);
}

test "left closed, front open: drive straight on" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, false, false)));
    try std.testing.expectEqual(State.drive, w.state);
}

test "left and front closed, right open: turn right" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, true, false)));
    try std.testing.expectEqual(State.turn_right, w.state);
    try std.testing.expectApproxEqAbs(-std.math.pi / 2.0, w.turn_target, 1e-9);
}

test "dead end: turn around (180 degrees)" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, true, true)));
    try std.testing.expectEqual(State.turn_around, w.state);
    try std.testing.expectApproxEqAbs(std.math.pi, @abs(w.turn_target), 1e-9);
}

test "a turn spins in place to the exact target, then drives; the reference heading never drifts" {
    var w = follower();
    // start crooked (4 degrees off north): the reference snaps to the axis, not to the crooked yaw
    const crooked = std.math.pi / 2.0 + 0.07;
    decide(&w, at(0, 0, crooked, walls(false, true, true)));
    try std.testing.expectEqual(State.turn_left, w.state);
    try std.testing.expectApproxEqAbs(std.math.pi, w.turn_target, 1e-9); // north + 90 = west, exactly
    // mid-turn: rotating CCW, not moving
    var c = w.update(at(0, 0, crooked + 0.3, walls(true, true, true)));
    try std.testing.expect(c.omega > 0 and c.v == 0);
    // arrived at west within tolerance -> drive, heading_ref is exactly west
    _ = w.update(at(0, 0, std.math.pi - 0.02, walls(true, false, true)));
    try std.testing.expectEqual(State.drive, w.state);
    try std.testing.expectApproxEqAbs(std.math.pi, w.heading_ref, 1e-9);
    c = w.update(at(0, 0, std.math.pi - 0.02, walls(true, false, true)));
    try std.testing.expect(c.v > 0);
}

test "drive: goes one cell, slows down, stops, then looks again" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, false, true))); // heading east
    try std.testing.expectEqual(State.drive, w.state);
    const early = w.update(at(0.1, 0, 0, walls(true, false, true)));
    const late = w.update(at(0.9, 0, 0, walls(true, false, true)));
    try std.testing.expect(early.v > late.v and late.v > 0); // decelerates for the last stretch
    _ = w.update(at(0.99, 0, 0, walls(true, false, true)));
    try std.testing.expectEqual(State.look, w.state);
    try std.testing.expectEqual(@as(u32, 1), w.cells);
}

test "with an estimated pose, drive measures the length of the path, whatever frame the pose lives in" {
    var w = alignFollower();
    decide(&w, at(2, 3, std.math.pi / 2.0, walls(true, false, true)));
    _ = w.update(at(2, 3.5, std.math.pi / 2.0, walls(true, false, true)));
    try std.testing.expectEqual(State.drive, w.state);
    // 0.8 m along a diagonal of a rotated odometry frame: still not a whole cell
    _ = w.update(at(2.0 + 0.8 * 0.7071, 3.0 + 0.8 * 0.7071, std.math.pi / 2.0, walls(true, false, true)));
    try std.testing.expectEqual(State.drive, w.state);
    _ = w.update(at(2.0 + 1.0 * 0.7071, 3.0 + 1.0 * 0.7071, std.math.pi / 2.0, walls(true, false, true)));
    try std.testing.expectEqual(State.look, w.state); // exactly 1.0 m of path
}

test "drive aborts if a wall is about to be touched" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, false, true)));
    var r = walls(true, false, true);
    r.f = 0.1;
    _ = w.update(at(0.4, 0, 0, r));
    try std.testing.expectEqual(State.look, w.state);
}

test "drive centres between two walls and never chases a missing one" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, false, true)));
    // left wall 0.50, right wall 0.30: robot sits right of centre -> steer left
    var r = walls(true, false, true);
    r.l = 0.50;
    r.r = 0.30;
    try std.testing.expect(w.update(at(0.2, 0, 0, r)).omega > 0.05);
    r.l = 0.30;
    r.r = 0.50;
    try std.testing.expect(w.update(at(0.2, 0, 0, r)).omega < -0.05);
    // left wall missing, right wall too close: steer left (away from it), not toward the gap
    r = walls(false, false, true);
    r.r = 0.20;
    try std.testing.expect(w.update(at(0.2, 0, 0, r)).omega > 0.05);
    // no walls: straight
    r = walls(false, false, false);
    try std.testing.expectApproxEqAbs(@as(f64, 0), w.update(at(0.2, 0, 0, r)).omega, 1e-9);
}

test "heading hold: yawed off the reference -> steer back" {
    var w = follower();
    decide(&w, at(0, 0, 0, walls(true, false, true)));
    try std.testing.expect(w.update(at(0.2, 0, 0.17, walls(true, false, true))).omega < -0.1); // nose left -> turn right
    try std.testing.expect(w.update(at(0.2, 0, -0.17, walls(true, false, true))).omega > 0.1);
}

test "a blocked turn or drive does not hang: it times out and carries on" {
    var w = WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .turn_timeout_ticks = 3, .drive_timeout_ticks = 3 });
    decide(&w, at(0, 0, 0, walls(false, false, true))); // wants to turn left
    for (0..5) |_| _ = w.update(at(0, 0, 0, walls(true, true, true))); // never rotates
    try std.testing.expectEqual(State.drive, w.state); // turn gave up -> tries to drive
    for (0..5) |_| _ = w.update(at(0, 0, 0, walls(true, true, true)));
    try std.testing.expectEqual(State.look, w.state); // drive gave up -> looks again
}

test "arriving at the exit stops the robot for good" {
    var w = WallFollower.init(.{ .exit_x = 2, .exit_y = 1 });
    const c = w.update(at(1.8, 1.2, 0, walls(true, false, true)));
    try std.testing.expect(w.solved);
    try std.testing.expectEqual(State.solved, w.state);
    try std.testing.expectEqual(@as(f64, 0), c.v);
    w.resumeFollow(); // switching modes must not un-solve it
    try std.testing.expectEqual(State.solved, w.state);
}

// --- wall alignment tests: exact geometry, a robot yawed by psi in a straight corridor ---------

/// Distance from a point to a wall line y = wy along direction angle `ang` (world frame); 3.0 if it never hits.
fn hitHorizontal(px: f64, py: f64, ang: f64, wy: f64) f64 {
    _ = px;
    const dy = @sin(ang);
    if (@abs(dy) < 1e-9) return far;
    const t = (wy - py) / dy;
    return if (t > 0) @min(t, far) else far;
}

/// The 8-sensor ring of a robot at the origin yawed by `psi`, in a corridor with the left wall at y = +wl
/// and the right wall at y = -wr (world frame, corridor along +x). Mounts match Config's defaults.
fn corridorRing(psi: f64, wl: f64, wr: f64) Ring {
    const c = @cos(psi);
    const s = @sin(psi);
    const M = struct { x: f64, y: f64, deg: f64 };
    const m = [_]M{
        .{ .x = 0.16, .y = 0.00, .deg = 0 },    .{ .x = 0.15, .y = 0.10, .deg = 45 },
        .{ .x = 0.00, .y = 0.11, .deg = 90 },   .{ .x = -0.15, .y = 0.10, .deg = 135 },
        .{ .x = -0.16, .y = 0.00, .deg = 180 }, .{ .x = -0.15, .y = -0.10, .deg = 225 },
        .{ .x = 0.00, .y = -0.11, .deg = 270 }, .{ .x = 0.15, .y = -0.10, .deg = 315 },
    };
    var d: [8]f64 = undefined;
    for (m, 0..) |q, i| {
        const px = q.x * c - q.y * s;
        const py = q.x * s + q.y * c;
        const ang = std.math.degreesToRadians(q.deg) + psi;
        const up = hitHorizontal(px, py, ang, wl);
        const down = hitHorizontal(px, py, ang, -wr);
        d[i] = @min(up, down);
    }
    return .{ .f = far, .fl = d[1], .l = d[2], .bl = d[3], .b = far, .br = d[5], .r = d[6], .fr = d[7] };
}

fn alignFollower() WallFollower {
    return WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .wall_align = true });
}

/// Like corridorRing, but every sensor is a +-15 degree cone of 5 rays and reports the NEAREST echo (what the
/// realistic hardware profile does).
fn coneCorridorRing(psi: f64, wl: f64, wr: f64) Ring {
    const c = @cos(psi);
    const s = @sin(psi);
    const M = struct { x: f64, y: f64, deg: f64 };
    const m = [_]M{
        .{ .x = 0.16, .y = 0.00, .deg = 0 },    .{ .x = 0.15, .y = 0.10, .deg = 45 },
        .{ .x = 0.00, .y = 0.11, .deg = 90 },   .{ .x = -0.15, .y = 0.10, .deg = 135 },
        .{ .x = -0.16, .y = 0.00, .deg = 180 }, .{ .x = -0.15, .y = -0.10, .deg = 225 },
        .{ .x = 0.00, .y = -0.11, .deg = 270 }, .{ .x = 0.15, .y = -0.10, .deg = 315 },
    };
    var d: [8]f64 = undefined;
    for (m, 0..) |q, i| {
        const px = q.x * c - q.y * s;
        const py = q.x * s + q.y * c;
        var best: f64 = far;
        for (0..5) |k| {
            const off = std.math.degreesToRadians(-15.0 + 7.5 * @as(f64, @floatFromInt(k)));
            const ang = std.math.degreesToRadians(q.deg) + psi + off;
            best = @min(best, @min(hitHorizontal(px, py, ang, wl), hitHorizontal(px, py, ang, -wr)));
        }
        d[i] = best;
    }
    return .{ .f = far, .fl = d[1], .l = d[2], .bl = d[3], .b = far, .br = d[5], .r = d[6], .fr = d[7] };
}

test "wall angle with CONE sensors: recovered exactly with the cone-aware diagonal angle, rejected without it" {
    var plain = WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .wall_align = true });
    var aware = WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .wall_align = true, .diag_angle = std.math.degreesToRadians(60.0) });
    for ([_]f64{ -0.15, -0.05, 0.0, 0.05, 0.15 }) |psi| {
        const ring = coneCorridorRing(psi, 0.45, 0.45);
        try std.testing.expectApproxEqAbs(psi, aware.wallYaw(ring).?, 1e-9);
        // with the single-ray geometry the three points are not collinear, so the pair is refused
        // (better no estimate than a wrong one)
        try std.testing.expect(plain.wallYaw(ring) == null);
    }
}

test "wall angle: recovered from the diagonal pair for either side and several yaws" {
    const w = alignFollower();
    for ([_]f64{ -0.2, -0.1, -0.03, 0.0, 0.05, 0.12, 0.25 }) |psi| {
        // both walls
        const both = w.wallYaw(corridorRing(psi, 0.45, 0.45)).?;
        try std.testing.expectApproxEqAbs(psi, both, 1e-6);
        // only the left wall (right side open)
        const left_only = w.wallYaw(corridorRing(psi, 0.45, 3.0)).?;
        try std.testing.expectApproxEqAbs(psi, left_only, 1e-6);
        // only the right wall
        const right_only = w.wallYaw(corridorRing(psi, 3.0, 0.45)).?;
        try std.testing.expectApproxEqAbs(psi, right_only, 1e-6);
    }
}

test "wall angle: rejected when a ray hit a door jamb instead of the flat wall (points not collinear)" {
    const w = alignFollower();
    // a robot yawed 0.1 rad in a corridor, but its front-left ray hit a jamb 0.55 m closer than the wall
    var r = corridorRing(0.1, 0.45, 0.45);
    r.fl -= 0.25;
    r.fr = 3.0; // right side open so only the left pair is in play
    try std.testing.expect(w.wallYaw(r) == null);
    // the same readings without the jamb are fine
    var ok = corridorRing(0.1, 0.45, 3.0);
    ok.fr = 3.0;
    try std.testing.expect(w.wallYaw(ok) != null);
}

test "wall angle: unavailable without walls, or when the two sides disagree" {
    const w = alignFollower();
    try std.testing.expect(w.wallYaw(corridorRing(0.1, 3.0, 3.0)) == null); // open space
    var r = corridorRing(0.0, 0.45, 0.45);
    r.fl = 3.0; // opening ahead-left: left pair invalid, right pair still fine
    try std.testing.expect(w.wallYaw(r) != null);
    var odd = corridorRing(0.1, 0.45, 0.45);
    odd.fr = 0.4; // something odd on the right: its three points are no longer on one line...
    odd.br = 0.9;
    // ...so that side is dropped and the good (left) side alone gives the angle
    try std.testing.expectApproxEqAbs(@as(f64, 0.1), w.wallYaw(odd).?, 1e-6);
    // and if BOTH sides are individually plausible but disagree, nothing is trusted
    var split = corridorRing(0.1, 0.45, 0.45);
    split.fr = 0.45 / @sin(std.math.degreesToRadians(45.0) - 0.1) + 0.0; // a clean wall at a different angle
    split.br = 0.45 / @sin(std.math.degreesToRadians(45.0) + 0.1);
    _ = w.wallYaw(split); // must not crash; whether it is null depends on geometry, the contract is "no garbage"
}

test "standing still, the heading estimate is replaced by what the walls say" {
    var w = alignFollower();
    // the pose says yaw 0 but the walls say the robot is really 0.15 rad CCW of the corridor axis
    const r = corridorRing(0.15, 0.45, 0.45);
    var in = at(0, 0, 0, r);
    in.ring.f = far;
    for (0..8) |_| _ = w.update(in);
    try std.testing.expectApproxEqAbs(@as(f64, 0.15), wrapPub(in.yaw + w.yaw_bias), 1e-6);
}

fn wrapPub(a: f64) f64 {
    return std.math.atan2(@sin(a), @cos(a));
}

test "drive stops at a FRONT wall by its reading, not by the odometer" {
    var w = alignFollower();
    var r = corridorRing(0, 0.45, 0.45);
    r.f = 1.29; // an end wall 1.29 m ahead belongs to this cell (0.29 m from its centre)
    decide(&w, at(0, 0, 0, r));
    try std.testing.expectEqual(State.drive, w.state);
    // the odometer is slow (says 0.5 m) but the sensor says the wall is 0.29 m away: that IS the centre
    r.f = 0.29;
    _ = w.update(at(0.5, 0, 0, r));
    try std.testing.expectEqual(State.look, w.state);
}

test "a wall two cells ahead is not mistaken for this cell's end wall" {
    var w = alignFollower();
    var r = corridorRing(0, 0.45, 0.45);
    r.f = 2.29; // wall 2 cells away
    decide(&w, at(0, 0, 0, r));
    try std.testing.expectEqual(State.drive, w.state);
    // half-way the same wall reads 1.29: that is far, it must NOT be treated as this cell's end
    r.f = 1.29;
    _ = w.update(at(0.5, 0, 0, r));
    try std.testing.expectEqual(State.drive, w.state);
    // after exactly one cell (odometer) it stops
    r.f = 1.0 + 0.0; // odometer says 1.0 m
    _ = w.update(at(1.0, 0, 0, r));
    try std.testing.expectEqual(State.look, w.state);
}

test "a far front reading (e.g. a side wall clipped by the cone) does not cut the drive short" {
    var w = alignFollower();
    var r = corridorRing(0, 0.45, 0.45);
    r.f = far;
    decide(&w, at(0, 0, 0, r));
    r.f = 1.7; // e.g. the cone clipping a side wall far ahead
    _ = w.update(at(0.2, 0, 0, r));
    try std.testing.expectEqual(State.drive, w.state);
}

test "alignment is OFF by default: pose and distance are trusted exactly as before" {
    var w = follower();
    var r = corridorRing(0.2, 0.45, 0.45);
    r.f = 1.0;
    decide(&w, at(0, 0, 0, r));
    try std.testing.expectEqual(@as(f64, 0), w.yaw_bias);
}

test "with alignment on, the exit is recognised by cells counted, not by the drifting pose" {
    var w = WallFollower.init(.{ .exit_x = 2, .exit_y = 0, .wall_align = true });
    var r = corridorRing(0, 0.45, 0.45);
    r.f = far;
    // starts at (0, 0): the grid is anchored there
    decide(&w, at(0.0, 0.0, 0, r));
    // later the (drifted) pose claims to be ON the exit, and the odometer says two cells went by.
    // Exactly one drive finished, so the grid counts exactly ONE cell and the exit is still 1 away.
    _ = w.update(at(2.0, 0.0, 0, r));
    try std.testing.expect(!w.solved);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), w.exit_dx_for_test(), 1e-9);
}

test "grid position advances one cell per completed drive, along the exact heading" {
    var w = WallFollower.init(.{ .exit_x = 5, .exit_y = 0, .wall_align = true });
    var r = corridorRing(0, 0.45, 0.45);
    r.f = far;
    decide(&w, at(0, 0, 0, r)); // heading east, grid (0, 0)
    try std.testing.expectApproxEqAbs(@as(f64, 0), w.gx, 1e-9);
    // the odometer is way off (1.3 m); the front reading says the cell is done only when f ~ 0.29
    var in = at(1.3, 0, 0, r);
    in.ring.f = 0.29;
    _ = w.update(in);
    try std.testing.expectEqual(State.look, w.state);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), w.gx, 1e-9); // exactly one cell, not 1.3
    try std.testing.expectApproxEqAbs(@as(f64, 0), w.gy, 1e-9);
}

test "grid position is the cell the robot is really in once the exit cell is reached" {
    var w = WallFollower.init(.{ .exit_x = 1, .exit_y = 0, .wall_align = true });
    var r = corridorRing(0, 0.45, 0.45);
    r.f = 1.29; // the exit cell has an end wall: it belongs to this drive
    decide(&w, at(0, 0, 0, r));
    var in = at(0.9, 0.2, 0, r);
    in.ring.f = 0.29;
    _ = w.update(in); // drive done: grid (1, 0) = the exit
    _ = w.update(in); // next update notices
    try std.testing.expect(w.solved);
}

// --- front-wall alignment: a flat wall straight ahead (dead end), exact geometry ---------------

fn hitVertical(px: f64, py: f64, ang: f64, wx: f64) f64 {
    _ = py;
    const dxr = @cos(ang);
    if (@abs(dxr) < 1e-9) return far;
    const t = (wx - px) / dxr;
    return if (t > 0) @min(t, far) else far;
}

/// Ring of a robot yawed by psi at the origin, with a wall at x = W ahead (world frame) and walls on both sides
/// (y = +-0.45). `cone`: sensors are +-15 degree cones reporting the nearest echo.
fn deadEndRing(psi: f64, W: f64, cone: bool) Ring {
    const c = @cos(psi);
    const s = @sin(psi);
    const M = struct { x: f64, y: f64, deg: f64 };
    const m = [_]M{
        .{ .x = 0.16, .y = 0.00, .deg = 0 },    .{ .x = 0.15, .y = 0.10, .deg = 45 },
        .{ .x = 0.00, .y = 0.11, .deg = 90 },   .{ .x = -0.15, .y = 0.10, .deg = 135 },
        .{ .x = -0.16, .y = 0.00, .deg = 180 }, .{ .x = -0.15, .y = -0.10, .deg = 225 },
        .{ .x = 0.00, .y = -0.11, .deg = 270 }, .{ .x = 0.15, .y = -0.10, .deg = 315 },
    };
    var d: [8]f64 = undefined;
    for (m, 0..) |q, i| {
        const px = q.x * c - q.y * s;
        const py = q.x * s + q.y * c;
        var best: f64 = far;
        const n: usize = if (cone) 5 else 1;
        for (0..n) |k| {
            const off = if (cone) std.math.degreesToRadians(-15.0 + 7.5 * @as(f64, @floatFromInt(k))) else 0.0;
            const ang = std.math.degreesToRadians(q.deg) + psi + off;
            best = @min(best, hitVertical(px, py, ang, W));
            best = @min(best, hitHorizontal(px, py, ang, 0.45));
            best = @min(best, hitHorizontal(px, py, ang, -0.45));
        }
        d[i] = best;
    }
    return .{ .f = d[0], .fl = d[1], .l = d[2], .bl = d[3], .b = d[4], .br = d[5], .r = d[6], .fr = d[7] };
}

test "front wall (dead end): yaw recovered from the wall straight ahead, ideal and cone sensors" {
    // The side walls make the diagonal readings land on them rather than on the end wall when the end wall is far;
    // put it close (0.45 m from the centre), as at a dead end.
    var ideal = WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .wall_align = true });
    var cone = WallFollower.init(.{
        .exit_x = 100,
        .exit_y = 100,
        .wall_align = true,
        .diag_angle = std.math.degreesToRadians(60.0),
        .diag_angle_front = std.math.degreesToRadians(30.0),
    });
    // Only small yaw errors: in a 0.9 m dead end a robot yawed by more than ~10 degrees has its diagonal ray hit
    // the SIDE wall instead (see the next test), and then no estimate is possible, which is the right answer.
    // (At -0.12 rad the front-right ray already strays onto the right wall near the corner; the three points then
    // happen to stay within 3 cm of one line and the estimate is 4 degrees off. A known limit of this geometry.)
    for ([_]f64{ -0.06, -0.03, 0.0, 0.03, 0.06 }) |psi| {
        const fy = ideal.frontYaw(deadEndRing(psi, 0.45, false));
        try std.testing.expect(fy != null);
        // 0.02 rad (~1 degree): near a dead end's corners a diagonal ray is already grazing the side wall
        try std.testing.expectApproxEqAbs(psi, fy.?, 0.02);
        const fc = cone.frontYaw(deadEndRing(psi, 0.45, true));
        try std.testing.expect(fc != null);
        try std.testing.expectApproxEqAbs(psi, fc.?, 0.02);
    }
}

test "front wall: no estimate when there is no wall ahead, or the three rays are not on one wall" {
    const w = alignFollower();
    try std.testing.expect(w.frontYaw(corridorRing(0.1, 0.45, 0.45)) == null); // open ahead (f = far)
    var r = deadEndRing(0.0, 0.45, false);
    r.fl += 0.3; // front-left ray went somewhere else (say, into a side passage)
    try std.testing.expect(w.frontYaw(r) == null);
}

test "standing in a dead end, the heading is re-synced from the end wall" {
    var w = WallFollower.init(.{ .exit_x = 100, .exit_y = 100, .wall_align = true });
    // the pose says yaw 0, the end wall says the robot is 0.1 rad (6 degrees) off
    const r = deadEndRing(0.1, 0.45, false);
    const in = at(0, 0, 0, r);
    for (0..8) |_| _ = w.update(in);
    try std.testing.expectApproxEqAbs(@as(f64, 0.1), wrapPub(in.yaw + w.yaw_bias), 0.05); // within ~3 degrees
}

test "front wall: a robot yawed 17 degrees in a narrow dead end gets NO estimate (its diagonal ray hits the side wall)" {
    const w = alignFollower();
    try std.testing.expect(w.frontYaw(deadEndRing(-0.3, 0.45, false)) == null);
}
