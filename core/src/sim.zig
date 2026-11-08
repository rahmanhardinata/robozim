//! A loaded model + its simulation state. No I/O: the model arrives as bytes (MJB).
const std = @import("std");
const c = @import("mj.zig").c;

pub const Sim = struct {
    model: *c.mjModel,
    data: *c.mjData,

    pub const Error = error{ BadModel, OutOfMemory };

    /// `mjb` is a model produced by tools/mjcompile with the SAME MuJoCo version.
    pub fn init(mjb: []const u8) Error!Sim {
        const model = c.mj_loadModelBuffer(mjb.ptr, @intCast(mjb.len)) orelse return Error.BadModel;
        errdefer c.mj_deleteModel(model);
        const data = c.mj_makeData(model) orelse return Error.OutOfMemory;
        return .{ .model = model, .data = data };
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
};
