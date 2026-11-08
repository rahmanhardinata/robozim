//! A loaded model + its simulation state. No I/O: the model arrives as bytes (MJB).
const std = @import("std");
const mj = @import("mj.zig");
const c = mj.c;
const DiffDrive = @import("actuators.zig").DiffDrive;
const sensors = @import("sensors.zig");
const autopilot = @import("autopilot.zig");

pub const Pose2D = struct { x: f64, y: f64, yaw: f64 };

/// Who drives the robot: the host (keyboard / script calling `driveDiff`) or the built-in autopilot.
pub const Mode = enum(i32) { manual = 0, auto = 1 };

/// Autopilot control rate: 20 Hz of simulated time, independent of frame rate (deterministic).
const control_period_s = 0.05;

/// Autopilot plus the three range-sensor addresses it reads.
const Auto = struct {
    ap: autopilot.Autopilot,
    front: usize,
    left: usize,
    right: usize,
    range_max: f64,
};

pub const Sim = struct {
    model: *c.mjModel,
    data: *c.mjData,
    /// Present when the model defines a differential drive (see actuators.zig).
    drive: ?DiffDrive,
    /// Body named "base", used for the robot pose.
    base: ?usize,
    /// Present when the model has a drive, a base, sensors range_front/left/right.
    auto: ?Auto,
    mode: Mode = .manual,
    /// Physics steps since reset; the autopilot runs every `ctrl_every` steps.
    phase: u64 = 0,
    ctrl_every: u64,

    pub const Error = error{ BadModel, OutOfMemory };

    /// `mjb` is a model produced by tools/mjcompile with the SAME MuJoCo version.
    pub fn init(mjb: []const u8) Error!Sim {
        const model = c.mj_loadModelBuffer(mjb.ptr, @intCast(mjb.len)) orelse return Error.BadModel;
        errdefer c.mj_deleteModel(model);
        const data = c.mj_makeData(model) orelse return Error.OutOfMemory;
        c.mj_forward(model, data); // sensors/poses valid before the first step
        const drive = DiffDrive.fromModel(model);
        const base = mj.nameToId(model, c.mjOBJ_BODY, "base");
        const dt = model.*.opt.timestep;
        const every: u64 = @max(1, @as(u64, @intFromFloat(@round(control_period_s / dt))));
        var auto: ?Auto = null;
        if (drive != null and base != null) {
            if (sensors.sensorAdr(model, "range_front")) |f| if (sensors.sensorAdr(model, "range_left")) |l| if (sensors.sensorAdr(model, "range_right")) |r| {
                auto = .{
                    .ap = autopilot.Autopilot.init(mj.numericSlice(model, "patrol") orelse &.{}, .{ .period = @as(f64, @floatFromInt(every)) * dt }),
                    .front = f,
                    .left = l,
                    .right = r,
                    .range_max = mj.numeric(model, "range_max") orelse 6,
                };
            };
        }
        return .{ .model = model, .data = data, .drive = drive, .base = base, .auto = auto, .ctrl_every = every };
    }

    pub fn deinit(self: *Sim) void {
        c.mj_deleteData(self.data);
        c.mj_deleteModel(self.model);
        self.* = undefined;
    }

    pub fn step(self: *Sim, n: u32) void {
        for (0..n) |_| {
            if (self.mode == .auto and self.phase % self.ctrl_every == 0) self.autoTick();
            c.mj_step(self.model, self.data);
            self.phase += 1;
        }
    }

    pub fn reset(self: *Sim) void {
        c.mj_resetData(self.model, self.data);
        c.mj_forward(self.model, self.data);
        self.phase = 0;
        if (self.auto) |*a| a.ap.reset();
    }

    /// Switch between host control and the autopilot. False if the model cannot be autonomous.
    pub fn setMode(self: *Sim, mode: Mode) bool {
        if (mode == .auto) {
            const a = &(self.auto orelse return false);
            a.ap.resumeGoto();
        }
        self.mode = mode;
        _ = self.driveDiff(0, 0);
        return true;
    }

    /// One autopilot tick: read pose + ranges, command the wheels.
    fn autoTick(self: *Sim) void {
        const a = &(self.auto orelse return);
        const p = self.pose2d() orelse return;
        const sd = self.data.*.sensordata;
        const rd = struct {
            fn f(v: f64, max: f64) f64 {
                return if (v < 0) max else @min(v, max); // -1 would mean "no hit"
            }
        }.f;
        const cmd = a.ap.update(.{
            .x = p.x,
            .y = p.y,
            .yaw = p.yaw,
            .front = rd(sd[a.front], a.range_max),
            .left = rd(sd[a.left], a.range_max),
            .right = rd(sd[a.right], a.range_max),
        });
        _ = self.driveDiff(cmd.v, cmd.omega);
    }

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

    /// Planar pose of the "base" body (yaw from its quaternion).
    pub fn pose2d(self: *const Sim) ?Pose2D {
        const b = self.base orelse return null;
        const p = self.data.*.xpos[3 * b ..][0..3];
        const q = self.data.*.xquat[4 * b ..][0..4]; // w, x, y, z
        const yaw = std.math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
        return .{ .x = p[0], .y = p[1], .yaw = yaw };
    }
};
