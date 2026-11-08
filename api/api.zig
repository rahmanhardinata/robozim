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
//!   site_xpos  : f64  [nsite*3]   (data) -- a site's +z axis is the 3rd column of site_xmat
//!   site_xmat  : f64  [nsite*9]   (data, row-major 3x3)
//!   sensordata : f64  [nsensordata] (data); find a named sensor's index with simbot_find_sensor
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

// --- control, pose, sensors (robot-agnostic where possible) ---------------------------

/// Differential drive: body speed `v` (m/s forward) and yaw rate `omega` (rad/s, CCW).
/// Returns 0, or -1 if no model is loaded or the model has no differential drive.
export fn simbot_drive(v: f64, omega: f64) c_int {
    if (sim) |*s| return if (s.driveDiff(v, omega)) 0 else -1;
    return -1;
}

/// Writes x (m), y (m), yaw (rad) of the body named "base" to out[0..3]. 0 ok, -1 if unavailable.
export fn simbot_pose2d(out: [*]f64) c_int {
    const s = sim orelse return -1;
    const p = s.pose2d() orelse return -1;
    out[0] = p.x;
    out[1] = p.y;
    out[2] = p.yaw;
    return 0;
}

export fn simbot_nsensordata() i32 {
    return if (sim) |s| @intCast(s.model.*.nsensordata) else 0;
}

export fn simbot_sensordata_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.sensordata else null;
}

/// Index into sensordata of the named sensor, or -1.
export fn simbot_find_sensor(name: [*:0]const u8) i32 {
    const s = sim orelse return -1;
    const adr = core.sensors.sensorAdr(s.model, std.mem.span(name)) orelse return -1;
    return @intCast(adr);
}

/// Id of the named site, or -1.
export fn simbot_find_site(name: [*:0]const u8) i32 {
    const s = sim orelse return -1;
    const id = core.sensors.siteId(s.model, std.mem.span(name)) orelse return -1;
    return @intCast(id);
}

export fn simbot_nsite() i32 {
    return if (sim) |s| @intCast(s.model.*.nsite) else 0;
}

export fn simbot_site_xpos_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.site_xpos else null;
}

export fn simbot_site_xmat_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.site_xmat else null;
}

/// Value of a `<custom><numeric name=...>` entry of the loaded model, or `fallback`.
export fn simbot_numeric(name: [*:0]const u8, fallback: f64) f64 {
    const s = sim orelse return fallback;
    return core.mj.numeric(s.model, std.mem.span(name)) orelse fallback;
}

