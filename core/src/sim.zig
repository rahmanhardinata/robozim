//! A loaded model + its simulation state. No I/O: the model arrives as bytes (MJB).
const std = @import("std");
const mj = @import("mj.zig");
const c = mj.c;
const DiffDrive = @import("actuators.zig").DiffDrive;
const sensors = @import("sensors.zig");
const autopilot = @import("autopilot.zig");
const wallfollow = @import("wallfollow.zig");
const hardware = @import("hardware.zig");
const logic = @import("logic.zig");
const Motor = @import("actuators.zig").Motor;

pub const Pose2D = struct { x: f64, y: f64, yaw: f64 };

/// Who drives the robot: the host, the built-in autopilot, or the visual graph.
pub const Mode = enum(i32) { manual = 0, auto = 1, logic = 2 };

/// Which built-in autopilot a model asks for (`<numeric name="autopilot_kind">`, default 0).
pub const AutoKind = enum(i32) { waypoint = 0, maze = 1 };

/// Control rate: 20 Hz of simulated time, independent of frame rate.
const control_period_s = 0.05;

pub const Nav = union(enum) {
    /// Patrol route + click-to-goal with obstacle avoidance (3 range sensors).
    waypoint: autopilot.Autopilot,
    /// Left-hand wall follower (ring of 8 ultrasonic sensors).
    maze: wallfollow.WallFollower,
};

/// The target the autopilot is heading for; `kind` 0 = patrol point, 1 = clicked goal, 2 = maze exit.
pub const Target = struct { x: f64, y: f64, kind: i32 };

/// Autopilot plus the range-sensor addresses (indices into `sensordata`) it reads.
pub const Auto = struct {
    nav: Nav,
    /// Waypoint navigation: front, front-left (+45), front-right (-45).
    front: usize = 0,
    left: usize = 0,
    right: usize = 0,
    /// Maze: the ring [f, fl, l, bl, b, br, r, fr].
    ring: [8]usize = @splat(0),
    range_max: f64,
    /// Simulated time at which the maze was solved.
    solved_at: ?f64 = null,
};

/// Sensor names of the 8-sensor ring, in the order wallfollow.Ring expects.
const ring_names = [8][:0]const u8{
    "range_front", "range_left", "range_left90", "range_rear_left",
    "range_rear",  "range_rear_right", "range_right90", "range_right",
};

pub const Sim = struct {
    model: *c.mjModel,
    data: *c.mjData,
    /// Present when the model defines a differential drive (see actuators.zig).
    drive: ?DiffDrive,
    /// Body named "base", used for the robot pose.
    base: ?usize,
    /// Present when the model has a drive, a base and the sensors its autopilot needs.
    auto: ?Auto,
    /// Virtual sensors, encoders and odometry (hardware.zig); present for robots with a drive + the 3 front sensors.
    hw: ?hardware.Hardware,
    /// The autopilot navigates by odometry (an estimate that drifts) instead of the simulator's true pose.
    use_odometry: bool = false,
    mode: Mode = .manual,
    graph: ?logic.Graph = null,
    logic_decision: ?logic.Decision = null,
    /// Physics steps since reset; the controllers and hardware tick run every `ctrl_every` steps.
    phase: u64 = 0,
    ctrl_every: u64,

    pub const Error = error{ BadModel, OutOfMemory };

    /// `mjb` is a model produced by tools/mjcompile with the SAME MuJoCo version.
    pub fn init(mjb: []const u8) Error!Sim {
        const size = std.math.cast(c.mjtSize, mjb.len) orelse return Error.BadModel;
        const model = c.mj_loadModelBuffer(mjb.ptr, size) orelse return Error.BadModel;
        errdefer c.mj_deleteModel(model);
        const data = c.mj_makeData(model) orelse return Error.OutOfMemory;
        c.mj_forward(model, data); // sensors/poses valid before the first step
        const drive = DiffDrive.fromModel(model);
        const base = mj.nameToId(model, c.mjOBJ_BODY, "base");
        const dt = model.*.opt.timestep;
        const every: u64 = @max(1, @as(u64, @intFromFloat(@round(control_period_s / dt))));
        const auto: ?Auto = if (drive != null and base != null) buildAuto(model, every, dt) else null;
        var hw: ?hardware.Hardware = null;
        if (drive != null and base != null) {
            const p = poseOf(data, base.?);
            hw = hardware.Hardware.init(model, data, base.?, drive.?.radius, drive.?.track, mj.numeric(model, "range_max") orelse 6, .{ .x = p.x, .y = p.y, .yaw = p.yaw });
            if (hw) |*h| h.tick(model, data); // readings valid before the first step
        }
        return .{ .model = model, .data = data, .drive = drive, .base = base, .auto = auto, .hw = hw, .ctrl_every = every };
    }

    fn buildAuto(model: *const c.mjModel, every: u64, dt: f64) ?Auto {
        const range_max = mj.numeric(model, "range_max") orelse 6;
        const kind: i32 = @intFromFloat(mj.numeric(model, "autopilot_kind") orelse 0);
        if (kind == @intFromEnum(AutoKind.maze)) {
            var a = Auto{ .nav = undefined, .range_max = range_max };
            for (ring_names, 0..) |name, i| a.ring[i] = sensors.sensorAdr(model, name) orelse return null;
            const exit = mj.numericSlice(model, "maze_exit") orelse return null;
            if (exit.len < 2) return null;
            // <numeric name="maze_size" data="cells pitch">: how far one drive goes.
            const size = mj.numericSlice(model, "maze_size");
            const cell = if (size) |sz| (if (sz.len >= 2) sz[1] else 1.0) else 1.0;
            a.nav = .{ .maze = wallfollow.WallFollower.init(.{ .exit_x = exit[0], .exit_y = exit[1], .cell = cell }) };
            return a;
        }
        const f = sensors.sensorAdr(model, "range_front") orelse return null;
        const l = sensors.sensorAdr(model, "range_left") orelse return null;
        const r = sensors.sensorAdr(model, "range_right") orelse return null;
        return .{
            .nav = .{ .waypoint = autopilot.Autopilot.init(mj.numericSlice(model, "patrol") orelse &.{}, .{ .period = @as(f64, @floatFromInt(every)) * dt }) },
            .front = f,
            .left = l,
            .right = r,
            .range_max = range_max,
        };
    }

    pub fn deinit(self: *Sim) void {
        c.mj_deleteData(self.data);
        c.mj_deleteModel(self.model);
        self.* = undefined;
    }

    pub fn step(self: *Sim, n: u32) void {
        for (0..n) |_| {
            if (self.phase % self.ctrl_every == 0) {
                if (self.hw) |*h| h.tick(self.model, self.data);
                switch (self.mode) {
                    .manual => {},
                    .auto => self.autoTick(),
                    .logic => self.logicTick(),
                }
            }
            c.mj_step(self.model, self.data);
            self.phase += 1;
        }
    }

    pub fn reset(self: *Sim) void {
        c.mj_resetData(self.model, self.data);
        c.mj_forward(self.model, self.data);
        self.phase = 0;
        self.logic_decision = null;
        if (self.hw) |*h| {
            if (self.pose2d()) |p| h.reset(self.data, .{ .x = p.x, .y = p.y, .yaw = p.yaw });
            h.tick(self.model, self.data);
        }
        if (self.auto) |*a| {
            switch (a.nav) {
                .waypoint => |*w| w.reset(),
                .maze => |*m| m.reset(),
            }
            a.solved_at = null;
        }
    }

    /// Switch controllers and clear the outgoing wheel command.
    pub fn setMode(self: *Sim, mode: Mode) bool {
        if (mode == .auto) {
            const a = &(self.auto orelse return false);
            switch (a.nav) {
                .waypoint => |*w| w.resumeGoto(),
                .maze => |*m| m.resumeFollow(),
            }
        }
        if (mode == .logic and self.graph == null) return false;
        self.mode = mode;
        self.logic_decision = null;
        _ = self.driveDiff(0, 0);
        return true;
    }

    /// The first graph supports the arena robot's front ultrasonic sensor.
    pub fn supportsLogic(self: *const Sim) bool {
        return self.hw != null and self.autoKind() == .waypoint;
    }

    pub fn runLogic(self: *Sim, graph: logic.Graph) bool {
        if (!self.supportsLogic()) return false;
        self.graph = graph;
        return self.setMode(.logic);
    }

    fn logicTick(self: *Sim) void {
        const graph = self.graph orelse return;
        const decision = graph.evaluate(self.hw.?.us[0]);
        self.logic_decision = decision;
        const cmd = decision.action.command();
        _ = self.driveDiff(cmd.v, cmd.omega);
    }

    fn clampRange(v: f64, max: f64) f64 {
        return if (v < 0) max else @min(v, max); // a negative reading means "no hit"
    }

    /// What the autopilot sees on ultrasonic slot `slot`: the virtual hardware's reading when there is
    /// one, else the raw MuJoCo rangefinder at `raw_adr`.
    fn ultrasonic(self: *const Sim, slot: usize, raw_adr: usize, range_max: f64) f64 {
        if (self.hw) |h| return h.us[slot];
        return clampRange(self.data.*.sensordata[raw_adr], range_max);
    }

    /// The pose the autopilot navigates by.
    fn controlPose(self: *const Sim) ?Pose2D {
        if (self.use_odometry) {
            if (self.hw) |h| {
                const o = h.odomPose();
                return .{ .x = o.x, .y = o.y, .yaw = o.yaw };
            }
        }
        return self.pose2d();
    }

    /// One autopilot tick: read pose + ranges, command the wheels.
    fn autoTick(self: *Sim) void {
        const a = &(self.auto orelse return);
        const p = self.controlPose() orelse return;
        const rm = a.range_max;
        const cmd: struct { v: f64, omega: f64 } = switch (a.nav) {
            .waypoint => |*w| blk: {
                const r = w.update(.{
                    .x = p.x,
                    .y = p.y,
                    .yaw = p.yaw,
                    .front = self.ultrasonic(0, a.front, rm),
                    .left = self.ultrasonic(1, a.left, rm),
                    .right = self.ultrasonic(7, a.right, rm),
                });
                break :blk .{ .v = r.v, .omega = r.omega };
            },
            .maze => |*m| blk: {
                const rg = a.ring;
                const r = m.update(.{ .x = p.x, .y = p.y, .yaw = p.yaw, .ring = .{
                    .f = self.ultrasonic(0, rg[0], rm),
                    .fl = self.ultrasonic(1, rg[1], rm),
                    .l = self.ultrasonic(2, rg[2], rm),
                    .bl = self.ultrasonic(3, rg[3], rm),
                    .b = self.ultrasonic(4, rg[4], rm),
                    .br = self.ultrasonic(5, rg[5], rm),
                    .r = self.ultrasonic(6, rg[6], rm),
                    .fr = self.ultrasonic(7, rg[7], rm),
                } });
                if (m.solved and a.solved_at == null) a.solved_at = self.data.*.time;
                break :blk .{ .v = r.v, .omega = r.omega };
            },
        };
        _ = self.driveDiff(cmd.v, cmd.omega);
    }

    // --- autopilot status, used by the C ABI and the tests -------------------------------

    /// 0..3 waypoint states (goto, avoid, backup, arrived); 4..8 maze states. Null without an autopilot.
    pub fn autoStateCode(self: *const Sim) ?i32 {
        const a = self.auto orelse return null;
        return switch (a.nav) {
            .waypoint => |w| @intFromEnum(w.state),
            .maze => |m| @intFromEnum(m.state),
        };
    }

    pub fn autoTarget(self: *const Sim) ?Target {
        const a = self.auto orelse return null;
        switch (a.nav) {
            .waypoint => |w| {
                const t = w.target() orelse return null;
                return .{ .x = t.x, .y = t.y, .kind = @intFromEnum(t.kind) };
            },
            .maze => |m| return .{ .x = m.cfg.exit_x, .y = m.cfg.exit_y, .kind = 2 },
        }
    }

    /// Waypoints reached (waypoint nav) or 1 once the maze is solved.
    pub fn autoReached(self: *const Sim) u32 {
        const a = self.auto orelse return 0;
        return switch (a.nav) {
            .waypoint => |w| w.reached,
            .maze => |m| if (m.solved) 1 else 0,
        };
    }

    pub fn autoSkipped(self: *const Sim) u32 {
        const a = self.auto orelse return 0;
        return switch (a.nav) {
            .waypoint => |w| w.skipped,
            .maze => 0,
        };
    }

    /// 90-degree turns made by the maze solver (0 for other autopilots).
    pub fn autoTurns(self: *const Sim) u32 {
        const a = self.auto orelse return 0;
        return switch (a.nav) {
            .maze => |m| m.turns,
            else => 0,
        };
    }

    /// Simulated time at which the maze was solved, if it has been.
    pub fn solvedAt(self: *const Sim) ?f64 {
        const a = self.auto orelse return null;
        return a.solved_at;
    }

    /// Which autopilot the model has, if any.
    pub fn autoKind(self: *const Sim) ?AutoKind {
        const a = self.auto orelse return null;
        return switch (a.nav) {
            .waypoint => .waypoint,
            .maze => .maze,
        };
    }

    /// Send the waypoint autopilot to (x, y). False for models without one (e.g. the maze).
    pub fn gotoXY(self: *Sim, x: f64, y: f64) bool {
        const a = &(self.auto orelse return false);
        switch (a.nav) {
            .waypoint => |*w| {
                w.setClick(x, y);
                return true;
            },
            .maze => return false,
        }
    }

    pub fn cancelGoal(self: *Sim) void {
        const a = &(self.auto orelse return);
        switch (a.nav) {
            .waypoint => |*w| w.clearClick(),
            .maze => {},
        }
    }

    // --- virtual hardware -----------------------------------------------------------------

    /// Choose the sensor profile and where the autopilot gets its pose. False if the robot has no
    /// virtual hardware. Switching odometry on re-anchors it on the true pose (no jump).
    pub fn setHardware(self: *Sim, realistic: bool, odometry: bool) bool {
        const h = &(self.hw orelse return false);
        h.setProfile(if (realistic) .realistic else .ideal);
        // An estimated pose drifts: the maze solver then needs wall alignment (see wallfollow.Config.wall_align).
        if (self.auto) |*a| switch (a.nav) {
            .maze => |*m| {
                m.cfg.wall_align = odometry;
                // the diagonal echo comes from the cone ray nearest the wall's normal (see Config.diag_angle)
                m.cfg.diag_angle = std.math.degreesToRadians(45.0 + h.ucfg.cone_half_deg);
                m.cfg.diag_angle_front = std.math.degreesToRadians(45.0 - h.ucfg.cone_half_deg);
            },
            else => {},
        };
        if (odometry and !self.use_odometry) {
            if (self.pose2d()) |p| h.setOdometry(.{ .x = p.x, .y = p.y, .yaw = p.yaw });
        }
        self.use_odometry = odometry;
        h.tick(self.model, self.data); // fresh readings under the new profile
        return true;
    }

    /// Arduino-style motor command: duty -255..255 per wheel (dead band, saturation).
    pub fn setPwm(self: *Sim, left: i32, right: i32) bool {
        const dd = self.drive orelse return false;
        const motor = Motor{};
        dd.applyWheels(self.data, motor.pwmToRadS(left), motor.pwmToRadS(right));
        return true;
    }

    /// Pose estimated from the wheel encoders (dead reckoning).
    pub fn odomPose(self: *const Sim) ?Pose2D {
        const h = self.hw orelse return null;
        const o = h.odomPose();
        return .{ .x = o.x, .y = o.y, .yaw = o.yaw };
    }

    // --- basics ---------------------------------------------------------------------------

    pub fn time(self: *const Sim) f64 {
        return self.data.*.time;
    }

    pub fn timestep(self: *const Sim) f64 {
        return self.model.*.opt.timestep;
    }

    /// Command the differential drive. False if the model has none.
    pub fn driveDiff(self: *Sim, v: f64, omega: f64) bool {
        const dd = self.drive orelse return false;
        dd.apply(self.data, v, omega);
        return true;
    }

    /// Planar pose of the "base" body (yaw from its quaternion): the simulator's ground truth.
    pub fn pose2d(self: *const Sim) ?Pose2D {
        const b = self.base orelse return null;
        return poseOf(self.data, b);
    }
};

fn poseOf(data: *const c.mjData, body: usize) Pose2D {
    const p = data.xpos[3 * body ..][0..3];
    const q = data.xquat[4 * body ..][0..4]; // w, x, y, z
    const yaw = std.math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
    return .{ .x = p[0], .y = p[1], .yaw = yaw };
}
