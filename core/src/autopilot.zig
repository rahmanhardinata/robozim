//! Autonomous waypoint navigation with reactive obstacle avoidance.
//!
//! Pure logic: `update` maps (pose, 3 range readings) to a (v, omega) command. It touches no
//! MuJoCo state, so it is unit-testable and runs identically in wasm, native and Python.
//! `Sim` owns one and calls `update` at a fixed control rate (see sim.zig).
//!
//! Behaviour (a port of the archived prototype's waypoint navigator + avoidance state machine):
//!   goto    : P-control on heading; turn in place first when the heading error is large.
//!   avoid   : obstacle ahead -> commit to a turn direction until the way is clear, then bypass.
//!   backup  : too close to something -> reverse while turning.
//!   arrived : stop for a moment, then take the next patrol point (or clear the clicked goal).
const std = @import("std");

pub const State = enum(i32) { goto = 0, avoid = 1, backup = 2, arrived = 3 };
pub const GoalKind = enum(i32) { patrol = 0, click = 1 };

pub const Input = struct {
    x: f64,
    y: f64,
    yaw: f64,
    /// Range readings in metres, already clamped to the sensor's max range.
    front: f64,
    left: f64,
    right: f64,
};

pub const Cmd = struct { v: f64, omega: f64 };

/// Tunables. Times are in control ticks (1 tick = `period` seconds of simulated time).
pub const Config = struct {
    period: f64 = 0.05,
    arrive_tol: f64 = 0.22,
    v_max: f64 = 0.6,
    v_min: f64 = 0.25,
    w_max: f64 = 2.0,
    /// Heading error above which the robot turns in place before driving (rad).
    turn_first: f64 = 0.75,
    front_avoid: f64 = 0.8,
    front_backup: f64 = 0.28,
    side_avoid: f64 = 0.4,
    /// Free distance ahead required to leave `avoid`.
    front_clear: f64 = 1.1,
    backup_ticks: u32 = 16,
    avoid_min_ticks: u32 = 10,
    bypass_ticks: u32 = 14,
    arrived_pause_ticks: u32 = 20,
    /// Closer than this to the goal, side obstacles no longer trigger avoidance (m).
    near_goal: f64 = 0.9,
    /// Give up on a waypoint after this many ticks (1800 ticks = 90 s at 20 Hz).
    waypoint_timeout_ticks: u32 = 1800,
};

pub const Autopilot = struct {
    cfg: Config = .{},
    /// Patrol route as flat (x, y) pairs; borrowed from the model (valid while the model lives).
    patrol: []const f64 = &.{},
    patrol_idx: usize = 0,
    click: ?[2]f64 = null,

    state: State = .goto,
    turn_dir: f64 = 1,
    lock_ticks: u32 = 0,
    backup_left: u32 = 0,
    bypass_left: u32 = 0,
    pause_left: u32 = 0,
    ticks_on_goal: u32 = 0,
    /// Waypoints reached / abandoned (timeout) since the last reset.
    reached: u32 = 0,
    skipped: u32 = 0,

    pub fn init(patrol: []const f64, cfg: Config) Autopilot {
        return .{ .cfg = cfg, .patrol = patrol };
    }

    /// Back to the start of the route with no clicked goal.
    pub fn reset(self: *Autopilot) void {
        const keep = .{ self.cfg, self.patrol };
        self.* = .{ .cfg = keep[0], .patrol = keep[1] };
    }

    /// Re-enter `goto` (used when auto mode is switched on); keeps route progress.
    pub fn resumeGoto(self: *Autopilot) void {
        self.state = .goto;
        self.lock_ticks = 0;
        self.backup_left = 0;
        self.bypass_left = 0;
        self.pause_left = 0;
    }

    pub fn setClick(self: *Autopilot, x: f64, y: f64) void {
        self.click = .{ x, y };
        self.ticks_on_goal = 0;
        self.resumeGoto();
    }

    pub fn clearClick(self: *Autopilot) void {
        self.click = null;
        self.ticks_on_goal = 0;
    }

    pub const Target = struct { x: f64, y: f64, kind: GoalKind };

    /// The point currently being driven to, or null when there is neither a click nor a route.
    pub fn target(self: *const Autopilot) ?Target {
        if (self.click) |c| return .{ .x = c[0], .y = c[1], .kind = .click };
        const n = self.patrol.len / 2;
        if (n == 0) return null;
        const i = self.patrol_idx % n;
        return .{ .x = self.patrol[2 * i], .y = self.patrol[2 * i + 1], .kind = .patrol };
    }

    fn advance(self: *Autopilot) void {
        if (self.click != null) {
            self.click = null;
        } else {
            const n = self.patrol.len / 2;
            if (n > 0) self.patrol_idx = (self.patrol_idx + 1) % n;
        }
        self.ticks_on_goal = 0;
    }

    fn wrap(a: f64) f64 {
        return std.math.atan2(@sin(a), @cos(a));
    }

    /// One control tick.
    pub fn update(self: *Autopilot, in: Input) Cmd {
        const cfg = self.cfg;
        const tgt = self.target() orelse return .{ .v = 0, .omega = 0 };

        // Pause after arriving, then move on to the next goal.
        if (self.state == .arrived) {
            if (self.pause_left > 0) {
                self.pause_left -= 1;
                return .{ .v = 0, .omega = 0 };
            }
            self.advance();
            self.state = .goto;
            return .{ .v = 0, .omega = 0 };
        }

        const dx = tgt.x - in.x;
        const dy = tgt.y - in.y;
        const dist = std.math.hypot(dx, dy);
        const err = wrap(std.math.atan2(dy, dx) - in.yaw);

        if (dist < cfg.arrive_tol) {
            self.reached += 1;
            self.state = .arrived;
            self.pause_left = cfg.arrived_pause_ticks;
            return .{ .v = 0, .omega = 0 };
        }

        self.ticks_on_goal += 1;
        if (self.ticks_on_goal > cfg.waypoint_timeout_ticks) {
            self.skipped += 1;
            self.advance();
            self.state = .goto;
            return .{ .v = 0, .omega = 0 };
        }

        // Which way to turn to get away from an obstacle: toward the freer side; if it is a
        // toss-up, toward the goal.
        const free_dir: f64 = blk: {
            if (@abs(in.left - in.right) > 0.15) break :blk if (in.left > in.right) 1.0 else -1.0;
            break :blk if (err >= 0) 1.0 else -1.0;
        };

        switch (self.state) {
            .backup => {
                if (self.backup_left > 0) self.backup_left -= 1;
                if (self.backup_left == 0) {
                    self.state = .avoid;
                    self.lock_ticks = cfg.avoid_min_ticks;
                }
                return .{ .v = -0.3, .omega = self.turn_dir * 1.6 };
            },
            .avoid => {
                if (in.front < cfg.front_backup) {
                    self.state = .backup;
                    self.backup_left = cfg.backup_ticks;
                    return .{ .v = 0, .omega = 0 };
                }
                if (self.lock_ticks > 0) self.lock_ticks -= 1;
                const clear = in.front > cfg.front_clear and in.left > cfg.side_avoid and in.right > cfg.side_avoid;
                if (self.lock_ticks == 0 and clear) {
                    // Turned away far enough: drive straight on for a moment so the next `goto`
                    // does not immediately steer back into the same obstacle.
                    self.state = .goto;
                    self.bypass_left = cfg.bypass_ticks;
                }
                return .{ .v = 0.12, .omega = self.turn_dir * 2.0 };
            },
            else => {},
        }

        // goto
        // An obstacle only matters if it is nearer than the goal: a goal parked next to a wall or a
        // partition must still be reachable. Close to the goal the side sensors are ignored too.
        const near_goal = dist < cfg.near_goal;
        const front_blocked = in.front < cfg.front_avoid and in.front < dist + 0.25;
        const side_blocked = !near_goal and (in.left < cfg.side_avoid or in.right < cfg.side_avoid);
        const blocked = front_blocked or side_blocked;
        if (in.front < cfg.front_backup and in.front < dist) {
            self.state = .backup;
            self.backup_left = cfg.backup_ticks;
            self.turn_dir = free_dir;
            return .{ .v = 0, .omega = 0 };
        }
        if (blocked) {
            self.state = .avoid;
            self.lock_ticks = cfg.avoid_min_ticks;
            self.bypass_left = 0;
            self.turn_dir = free_dir;
            return .{ .v = 0.12, .omega = self.turn_dir * 2.0 };
        }
        if (self.bypass_left > 0) {
            self.bypass_left -= 1;
            return .{ .v = 0.4, .omega = 0 };
        }
        if (@abs(err) > cfg.turn_first) {
            return .{ .v = 0.05, .omega = std.math.clamp(err * 2.8, -cfg.w_max, cfg.w_max) };
        }
        return .{
            .v = std.math.clamp(dist * 0.85, cfg.v_min, cfg.v_max),
            .omega = std.math.clamp(err * 2.2, -cfg.w_max, cfg.w_max),
        };
    }
};

// ---------------------------------------------------------------------------------------

const open_space: Input = .{ .x = 0, .y = 0, .yaw = 0, .front = 6, .left = 6, .right = 6 };

test "no route and no click: stand still" {
    var ap = Autopilot.init(&.{}, .{});
    const c = ap.update(open_space);
    try std.testing.expectEqual(@as(f64, 0), c.v);
    try std.testing.expectEqual(@as(f64, 0), c.omega);
}

test "goal straight ahead: drive forward, no turning" {
    var ap = Autopilot.init(&.{}, .{});
    ap.setClick(3, 0);
    const c = ap.update(open_space);
    try std.testing.expect(c.v > 0.2);
    try std.testing.expectApproxEqAbs(@as(f64, 0), c.omega, 1e-9);
}

test "goal to the left (+y): turn counter-clockwise; to the right: clockwise" {
    var ap = Autopilot.init(&.{}, .{});
    ap.setClick(0.5, 2);
    try std.testing.expect(ap.update(open_space).omega > 0);
    ap.setClick(0.5, -2);
    try std.testing.expect(ap.update(open_space).omega < 0);
}

test "goal behind: turn in place first (slow forward speed)" {
    var ap = Autopilot.init(&.{}, .{});
    ap.setClick(-3, 0.1);
    const c = ap.update(open_space);
    try std.testing.expect(c.v < 0.1);
    try std.testing.expect(@abs(c.omega) > 1);
}

test "obstacle ahead: avoid toward the freer side, then back up when too close" {
    var ap = Autopilot.init(&.{}, .{});
    ap.setClick(3, 0);
    var in = open_space;
    in.front = 0.6;
    in.left = 2.0;
    in.right = 0.7;
    var c = ap.update(in);
    try std.testing.expectEqual(State.avoid, ap.state);
    try std.testing.expect(c.omega > 0); // left is freer -> turn left (CCW)
    in.front = 0.2;
    c = ap.update(in);
    try std.testing.expectEqual(State.backup, ap.state);
    c = ap.update(in);
    try std.testing.expect(c.v < 0); // reversing
}

test "obstacle farther than the goal does not block it (goal next to a wall)" {
    var ap = Autopilot.init(&.{}, .{});
    ap.setClick(0.3, 0); // goal 0.3 m ahead
    var in = open_space;
    in.front = 0.7; // wall 0.4 m behind the goal (the robot's body needs ~0.25 m)
    in.right = 0.3; // partition beside us
    const c = ap.update(in);
    try std.testing.expectEqual(State.goto, ap.state);
    try std.testing.expect(c.v > 0.2);
}

test "arrive, pause, then advance along the patrol route" {
    const route = [_]f64{ 1, 0, 2, 0 };
    var ap = Autopilot.init(&route, .{ .arrived_pause_ticks = 2 });
    var in = open_space;
    in.x = 1.0; // on waypoint 0
    _ = ap.update(in);
    try std.testing.expectEqual(State.arrived, ap.state);
    try std.testing.expectEqual(@as(u32, 1), ap.reached);
    _ = ap.update(in);
    _ = ap.update(in);
    _ = ap.update(in); // pause over -> advance
    try std.testing.expectEqual(@as(usize, 1), ap.patrol_idx);
    try std.testing.expectEqual(State.goto, ap.state);
    const t = ap.target().?;
    try std.testing.expectEqual(@as(f64, 2), t.x);
}

test "a clicked goal takes priority over the route and is cleared on arrival" {
    const route = [_]f64{ 5, 5 };
    var ap = Autopilot.init(&route, .{ .arrived_pause_ticks = 0 });
    ap.setClick(1, 0);
    try std.testing.expectEqual(GoalKind.click, ap.target().?.kind);
    var in = open_space;
    in.x = 1;
    _ = ap.update(in); // arrive
    _ = ap.update(in); // pause 0 -> advance
    try std.testing.expectEqual(GoalKind.patrol, ap.target().?.kind);
}

test "unreachable waypoint is abandoned after the timeout" {
    const route = [_]f64{ 100, 0, 0, 100 };
    var ap = Autopilot.init(&route, .{ .waypoint_timeout_ticks = 5 });
    for (0..6) |_| _ = ap.update(open_space);
    try std.testing.expectEqual(@as(u32, 1), ap.skipped);
    try std.testing.expectEqual(@as(usize, 1), ap.patrol_idx);
}
