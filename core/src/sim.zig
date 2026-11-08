//! A loaded model + its simulation state. No I/O: the model arrives as bytes (MJB).
const std = @import("std");
const mj = @import("mj.zig");
const c = mj.c;
const DiffDrive = @import("actuators.zig").DiffDrive;

pub const Pose2D = struct { x: f64, y: f64, yaw: f64 };

pub const Sim = struct {
    model: *c.mjModel,
    data: *c.mjData,
    /// Present when the model defines a differential drive (see actuators.zig).
    drive: ?DiffDrive,
    /// Body named "base", used for the robot pose.
    base: ?usize,

    pub const Error = error{ BadModel, OutOfMemory };

    /// `mjb` is a model produced by tools/mjcompile with the SAME MuJoCo version.
    pub fn init(mjb: []const u8) Error!Sim {
        const model = c.mj_loadModelBuffer(mjb.ptr, @intCast(mjb.len)) orelse return Error.BadModel;
        errdefer c.mj_deleteModel(model);
        const data = c.mj_makeData(model) orelse return Error.OutOfMemory;
        c.mj_forward(model, data); // sensors/poses valid before the first step
        return .{
            .model = model,
            .data = data,
            .drive = DiffDrive.fromModel(model),
            .base = mj.nameToId(model, c.mjOBJ_BODY, "base"),
        };
    }

    pub fn deinit(self: *Sim) void {
        c.mj_deleteData(self.data);
        c.mj_deleteModel(self.model);
        self.* = undefined;
    }

    pub fn step(self: *Sim, n: u32) void {
        for (0..n) |_| c.mj_step(self.model, self.data);
    }

    pub fn reset(self: *Sim) void {
        c.mj_resetData(self.model, self.data);
        c.mj_forward(self.model, self.data);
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
