// Prototype: prove the MuJoCo engine (C part) links and runs from Zig.
const std = @import("std");
const c = @import("mujoco_c");

pub fn main() void {
    std.debug.print("mujoco version: {d} ({s})\n", .{ c.mj_version(), c.mj_versionString() });
    // Reference the core runtime API so the linker must resolve it.
    const f = &c.mj_step;
    const g = &c.mj_loadModelBuffer;
    const h = &c.mj_makeData;
    std.debug.print("step={*} loadModelBuffer={*} makeData={*}\n", .{ f, g, h });
}
