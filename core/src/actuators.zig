//! Actuation helpers. Robot parameters come from the model itself
//! (`<custom><numeric>` entries), so nothing about a robot is hard-coded here.
const mj = @import("mj.zig");
const c = mj.c;

/// Differential drive: two velocity actuators named "wheel_l" / "wheel_r"
/// (ctrl = wheel angular velocity, rad/s) plus numerics "wheel_radius", "track_width".
pub const DiffDrive = struct {
    left: usize,
    right: usize,
    radius: f64,
    track: f64,

    /// Null if the model has no differential drive.
    pub fn fromModel(m: *const c.mjModel) ?DiffDrive {
        const l = mj.nameToId(m, c.mjOBJ_ACTUATOR, "wheel_l") orelse return null;
        const r = mj.nameToId(m, c.mjOBJ_ACTUATOR, "wheel_r") orelse return null;
        const radius = mj.numeric(m, "wheel_radius") orelse return null;
        const track = mj.numeric(m, "track_width") orelse return null;
        if (radius <= 0 or track <= 0) return null;
        return .{ .left = l, .right = r, .radius = radius, .track = track };
    }

    /// Wheel angular velocities (rad/s) for body speed `v` (m/s, forward) and yaw rate
    /// `omega` (rad/s, counter-clockwise seen from above).
    pub fn wheelSpeeds(self: DiffDrive, v: f64, omega: f64) struct { left: f64, right: f64 } {
        const half = omega * self.track * 0.5;
        return .{ .left = (v - half) / self.radius, .right = (v + half) / self.radius };
    }

    /// Write the controls; MuJoCo clamps them to the actuators' ctrlrange.
    pub fn apply(self: DiffDrive, d: *c.mjData, v: f64, omega: f64) void {
        const w = self.wheelSpeeds(v, omega);
        d.ctrl[self.left] = w.left;
        d.ctrl[self.right] = w.right;
    }
};

test "wheelSpeeds: straight and in-place turn" {
    const std = @import("std");
    const dd = DiffDrive{ .left = 0, .right = 1, .radius = 0.05, .track = 0.28 };
    const straight = dd.wheelSpeeds(0.5, 0);
    try std.testing.expectApproxEqAbs(@as(f64, 10), straight.left, 1e-12);
    try std.testing.expectApproxEqAbs(straight.left, straight.right, 1e-12);
    const spin = dd.wheelSpeeds(0, 1.0); // CCW: right wheel forward, left backward
    try std.testing.expectApproxEqAbs(-spin.left, spin.right, 1e-12);
    try std.testing.expect(spin.right > 0);
}
