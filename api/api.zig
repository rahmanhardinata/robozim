//! The ONE public C ABI of simbot (rule 2). Both the wasm and the native
//! build export exactly these functions.
//!
//! Pointers returned by `simbot_*_ptr` point into the module's linear memory and
//! stay valid until the next `simbot_load`. Arrays are flat, row-major:
//!   geom_type  : i32  [ngeom]
//!   geom_size  : f64  [ngeom*3]   (model, constant)
//!   geom_rgba  : f32  [ngeom*4]   (model, constant)
//!   geom_xpos  : f64  [ngeom*3]   (data, changes every step)
//!   geom_xmat  : f64  [ngeom*9]   (data, row-major 3x3)
const std = @import("std");
const core = @import("core");
const Sim = core.Sim;

const gpa = std.heap.c_allocator;
var sim: ?Sim = null;

/// Allocate `n` bytes in module memory (JS writes the MJB here before `simbot_load`).
export fn simbot_alloc(n: usize) ?[*]u8 {
    const buf = gpa.alloc(u8, n) catch return null;
    return buf.ptr;
}

export fn simbot_free(p: ?[*]u8, n: usize) void {
    if (p) |ptr| gpa.free(ptr[0..n]);
}

/// Load a model from MJB bytes. Returns 0 on success, -1 on failure.
export fn simbot_load(mjb: [*]const u8, len: usize) c_int {
    if (sim) |*s| s.deinit();
    sim = Sim.init(mjb[0..len]) catch return -1;
    return 0;
}

export fn simbot_step(n: u32) void {
    if (sim) |*s| s.step(n);
}

export fn simbot_reset() void {
    if (sim) |*s| s.reset();
}

export fn simbot_time() f64 {
    return if (sim) |*s| s.time() else 0;
}

export fn simbot_timestep() f64 {
    return if (sim) |*s| s.timestep() else 0;
}

export fn simbot_ngeom() i32 {
    return if (sim) |s| @intCast(s.model.*.ngeom) else 0;
}

export fn simbot_geom_type_ptr() ?[*]const c_int {
    return if (sim) |s| s.model.*.geom_type else null;
}

export fn simbot_geom_size_ptr() ?[*]const f64 {
    return if (sim) |s| s.model.*.geom_size else null;
}

export fn simbot_geom_rgba_ptr() ?[*]const f32 {
    return if (sim) |s| s.model.*.geom_rgba else null;
}

export fn simbot_geom_xpos_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.geom_xpos else null;
}

export fn simbot_geom_xmat_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.geom_xmat else null;
}
