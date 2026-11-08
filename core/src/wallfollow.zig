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
};

pub const WallFollower = struct {
    cfg: Config,
    state: State = .look,
    /// Heading of the current / last move (rad), always a multiple of 90 degrees.
    heading_ref: f64 = 0,
    have_ref: bool = false,
    turn_target: f64 = 0,
    ticks: u32 = 0,
    /// Where the current drive started.
    sx: f64 = 0,
    sy: f64 = 0,
    /// 90/180-degree turns made and cells driven (for tests and the UI).
    turns: u32 = 0,
    cells: u32 = 0,
    solved: bool = false,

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

        if (!self.have_ref) {
            // First tick: lock onto the nearest axis of the grid.
            const q = std.math.pi / 2.0;
            self.heading_ref = wrap(@round(in.yaw / q) * q);
            self.have_ref = true;
        }

        if (std.math.hypot(in.x - cfg.exit_x, in.y - cfg.exit_y) < cfg.exit_tol) {
            self.solved = true;
            self.state = .solved;
        }

        switch (self.state) {
            .solved => return .{ .v = 0, .omega = 0 },

            .look => {
                self.ticks += 1;
                if (self.ticks <= cfg.settle_ticks) return .{ .v = 0, .omega = 0 };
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
                const s = self.spin(in.yaw);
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
                const hx = @cos(self.heading_ref);
                const hy = @sin(self.heading_ref);
                const travelled = (in.x - self.sx) * hx + (in.y - self.sy) * hy;
                const remaining = cfg.cell - travelled;
                if (remaining < 0.02 or rg.f < cfg.front_abort or self.ticks > cfg.drive_timeout_ticks) {
                    if (remaining < 0.1) self.cells += 1;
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
                const he = wrap(self.heading_ref + offset - in.yaw);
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

test "drive measures distance along the heading (north)" {
    var w = follower();
    decide(&w, at(2, 3, std.math.pi / 2.0, walls(true, false, true)));
    _ = w.update(at(2, 3.5, std.math.pi / 2.0, walls(true, false, true)));
    try std.testing.expectEqual(State.drive, w.state);
    _ = w.update(at(2.3, 3.99, std.math.pi / 2.0, walls(true, false, true))); // sideways drift does not count
    try std.testing.expectEqual(State.look, w.state);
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
