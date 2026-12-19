//! The ONE public C ABI of simbot (rule 2). Both the wasm and the native
//! build export exactly these functions.
//!
//! Pointers returned by `simbot_*_ptr` point into the module's linear memory and
//! stay valid until the next successful `simbot_load`. Arrays are flat, row-major:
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

/// Load a model from MJB bytes. Returns 0 on success, -1 on failure and retains the current model.
export fn simbot_load(mjb: [*]const u8, len: usize) c_int {
    const next = Sim.init(mjb[0..len]) catch return -1;
    if (sim) |*s| s.deinit();
    sim = next;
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

/// Geometry ID for a name, or -1 if absent.
export fn simbot_find_geom(name: [*:0]const u8) i32 {
    const s = sim orelse return -1;
    const id = core.mj.nameToId(s.model, core.mj.c.mjOBJ_GEOM, std.mem.span(name)) orelse return -1;
    return @intCast(id);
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
/// Returns 0, or -1 if host drive is unavailable (including while the visual graph controls it).
export fn simbot_drive(v: f64, omega: f64) c_int {
    const s = if (sim) |*current| current else return -1;
    if (s.mode == .logic) return -1;
    return if (s.driveDiff(v, omega)) 0 else -1;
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

// --- autopilot (see core/src/autopilot.zig) ---------------------------------------------

/// Who drives: 0 host, 1 built-in autopilot, 2 configured visual graph. 0 ok, -1 if unavailable.
export fn simbot_set_mode(mode: i32) c_int {
    const s = &(sim orelse return -1);
    const m = std.enums.fromInt(core.Mode, mode) orelse return -1;
    return if (s.setMode(m)) 0 else -1;
}

export fn simbot_mode() i32 {
    return if (sim) |s| @intFromEnum(s.mode) else 0;
}

/// Send the waypoint autopilot to (x, y) metres; replaces the patrol target until reached.
/// 0 ok, -1 if the model has no waypoint autopilot (e.g. the maze).
export fn simbot_goto(x: f64, y: f64) c_int {
    const s = &(sim orelse return -1);
    return if (s.gotoXY(x, y)) 0 else -1;
}

/// Drop a clicked goal and go back to the patrol route.
export fn simbot_cancel_goal() void {
    if (sim) |*s| s.cancelGoal();
}

/// Which autopilot the model has: 0 waypoint patrol / click-to-goal, 1 maze wall follower, -1 none.
export fn simbot_auto_kind() i32 {
    const s = sim orelse return -1;
    return if (s.autoKind()) |k| @intFromEnum(k) else -1;
}

/// Autopilot state. Waypoint: 0 goto, 1 avoid, 2 backup, 3 arrived.
/// Maze: 4 follow, 5 turn_right, 6 advance, 7 turn_left, 8 solved. -1 if there is no autopilot.
export fn simbot_auto_state() i32 {
    const s = sim orelse return -1;
    return s.autoStateCode() orelse -1;
}

/// Current target to out[0..3] = x, y, kind (0 patrol point, 1 clicked goal, 2 maze exit). 0 ok, -1 if none.
export fn simbot_auto_target(out: [*]f64) c_int {
    const s = sim orelse return -1;
    const t = s.autoTarget() orelse return -1;
    out[0] = t.x;
    out[1] = t.y;
    out[2] = @floatFromInt(t.kind);
    return 0;
}

/// Waypoints reached since the last reset (maze: 1 once solved).
export fn simbot_auto_reached() i32 {
    const s = sim orelse return 0;
    return @intCast(s.autoReached());
}

/// Waypoints abandoned by the timeout since the last reset.
export fn simbot_auto_skipped() i32 {
    const s = sim orelse return 0;
    return @intCast(s.autoSkipped());
}

/// Maze: 90-degree turns made so far.
export fn simbot_auto_turns() i32 {
    const s = sim orelse return 0;
    return @intCast(s.autoTurns());
}

/// Maze: simulated time (s) at which the exit was reached, or -1 if not yet.
export fn simbot_solved_at() f64 {
    const s = sim orelse return -1;
    return s.solvedAt() orelse -1;
}

// --- visual logic ------------------------------------------------------------------------

export fn simbot_supports_logic() c_int {
    const s = sim orelse return 0;
    return @intFromBool(s.supportsLogic());
}

/// Install the graph and give it control. Threshold in metres; actions: 0 forward, 1 left,
/// 2 right, 3 stop. Returns -1 for an invalid graph or unsupported model.
export fn simbot_run_logic(threshold: f64, near_action: i32, clear_action: i32) c_int {
    const s = if (sim) |*current| current else return -1;
    const near = std.enums.fromInt(core.logic.Action, near_action) orelse return -1;
    const clear = std.enums.fromInt(core.logic.Action, clear_action) orelse return -1;
    const graph = core.logic.Graph.init(threshold, near, clear) orelse return -1;
    return if (s.runLogic(graph)) 0 else -1;
}

/// Write the evaluated distance in metres and return the branch (0 near, 1 clear), or -1 before a tick.
export fn simbot_logic_status(distance: *f64) c_int {
    const s = sim orelse return -1;
    const decision = s.logic_decision orelse return -1;
    distance.* = decision.distance;
    return @backingInt(decision.branch);
}

// --- virtual hardware (core/src/hardware.zig) ---------------------------------------------

/// `realistic`: 0 = ideal sensors, 1 = HC-SR04-like (cone, noise, 1 cm steps, min range).
/// `odometry`: 0 = the autopilot uses the true pose, 1 = it uses the pose estimated from the encoders.
/// 0 ok, -1 if the robot has no virtual hardware.
export fn simbot_set_hardware(realistic: i32, odometry: i32) c_int {
    const s = &(sim orelse return -1);
    return if (s.setHardware(realistic != 0, odometry != 0)) 0 else -1;
}

/// Ultrasonic slots: 8, one every 45 degrees counter-clockwise from the front
/// (front, front-left, left, rear-left, rear, rear-right, right, front-right).
export fn simbot_us_count() i32 {
    return hardware_slots;
}

/// Latest ultrasonic readings in metres, one per slot; -1 where the robot has no sensor in that slot.
/// A reading equal to the sensor's maximum range means "no echo". Updated at 20 Hz of simulated time.
export fn simbot_us_ptr() ?[*]const f64 {
    const s = &(sim orelse return null);
    return if (s.hw) |*h| &h.us else null;
}

/// Encoder tick counts since reset: out[0] = left, out[1] = right (integers, as f64).
export fn simbot_encoders(out: [*]f64) c_int {
    const s = sim orelse return -1;
    const h = s.hw orelse return -1;
    out[0] = @floatFromInt(h.ticks_l);
    out[1] = @floatFromInt(h.ticks_r);
    return 0;
}

/// Pose estimated from the encoders: x (m), y (m), yaw (rad). 0 ok, -1 if unavailable.
export fn simbot_odom(out: [*]f64) c_int {
    const s = sim orelse return -1;
    const p = s.odomPose() orelse return -1;
    out[0] = p.x;
    out[1] = p.y;
    out[2] = p.yaw;
    return 0;
}

/// Arduino-style motor command: duty -255..255 per wheel. 0 ok, -1 if host drive is unavailable.
export fn simbot_set_pwm(left: i32, right: i32) c_int {
    const s = &(sim orelse return -1);
    if (s.mode == .logic) return -1;
    return if (s.setPwm(left, right)) 0 else -1;
}

const hardware_slots: i32 = core.hardware.slots;

// --- actuators, generic: any model's actuators can be driven without robot-specific code --------

/// Number of actuators (and the length of the `ctrl` array).
export fn simbot_nu() i32 {
    return if (sim) |s| @intCast(s.model.*.nu) else 0;
}

/// The control vector, one entry per actuator: write targets here (a position servo's target angle /
/// length, a velocity servo's speed, ...). Cleared to 0 by `simbot_reset`.
export fn simbot_ctrl_ptr() ?[*]f64 {
    return if (sim) |s| s.data.*.ctrl else null;
}

/// NUL-terminated name of actuator `i` (lives in the model; valid until the next `simbot_load`).
export fn simbot_actuator_name_ptr(i: i32) ?[*:0]const u8 {
    const s = sim orelse return null;
    if (i < 0 or i >= s.model.*.nu) return null;
    const adr: usize = @intCast(s.model.*.name_actuatoradr[@intCast(i)]);
    return @ptrCast(s.model.*.names + adr);
}

/// Control range of actuator `i` to out[0..2] = low, high. 0 ok, -1 if out of range / unlimited.
export fn simbot_actuator_range(i: i32, out: [*]f64) c_int {
    const s = sim orelse return -1;
    if (i < 0 or i >= s.model.*.nu) return -1;
    const k: usize = @intCast(i);
    if (!s.model.*.actuator_ctrllimited[k]) return -1;
    out[0] = s.model.*.actuator_ctrlrange[2 * k];
    out[1] = s.model.*.actuator_ctrlrange[2 * k + 1];
    return 0;
}

/// Where each actuator currently is: for a position servo on a joint, that joint's angle / displacement.
export fn simbot_actuator_length_ptr() ?[*]const f64 {
    return if (sim) |s| s.data.*.actuator_length else null;
}

// --- meshes (geom type 7): the triangles to draw ---------------------------------------------

/// For each geom, the id of its mesh (or -1 when it has none).
export fn simbot_geom_dataid_ptr() ?[*]const c_int {
    return if (sim) |s| s.model.*.geom_dataid else null;
}

/// Where mesh `mesh` lives in the shared arrays: out = [first vertex, vertex count, first face, face count].
/// 0 ok, -1 if there is no such mesh.
export fn simbot_mesh_info(mesh: i32, out: [*]i32) c_int {
    const s = sim orelse return -1;
    if (mesh < 0 or mesh >= s.model.*.nmesh) return -1;
    const k: usize = @intCast(mesh);
    out[0] = s.model.*.mesh_vertadr[k];
    out[1] = s.model.*.mesh_vertnum[k];
    out[2] = s.model.*.mesh_faceadr[k];
    out[3] = s.model.*.mesh_facenum[k];
    return 0;
}

/// All mesh vertices, 3 floats each, in the geom's own frame (MuJoCo has already re-centred them).
export fn simbot_mesh_vert_ptr() ?[*]const f32 {
    return if (sim) |s| s.model.*.mesh_vert else null;
}

/// All mesh triangles, 3 vertex indices each (relative to the mesh's first vertex).
export fn simbot_mesh_face_ptr() ?[*]const c_int {
    return if (sim) |s| s.model.*.mesh_face else null;
}
