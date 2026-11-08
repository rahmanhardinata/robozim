//! End-to-end check: load an MJB from memory, step the physics, verify a box
//! dropped from z=1 m comes to rest on the floor (z = half-size = 0.1 m).
//! Built for native and wasm32-wasi from the same source.
const std = @import("std");
const c = @import("mujoco_c");

const mjb = @embedFile("falling_box.mjb");

pub fn main() !void {
    const m = c.mj_loadModelBuffer(mjb.ptr, mjb.len) orelse return error.LoadFailed;
    defer c.mj_deleteModel(m);
    const d = c.mj_makeData(m) orelse return error.MakeDataFailed;
    defer c.mj_deleteData(d);

    const z0 = d.*.qpos[2];
    const steps: usize = @intFromFloat(2.0 / m.*.opt.timestep);
    for (0..steps) |_| c.mj_step(m, d);
    const z = d.*.qpos[2];

    std.debug.print("steps={d} dt={d} z0={d:.4} z_end={d:.4} time={d:.3}\n", .{ steps, m.*.opt.timestep, z0, z, d.*.time });
    if (!(z > 0.09 and z < 0.11)) return error.BoxDidNotRest;
    std.debug.print("OK: box rests on floor\n", .{});
}
