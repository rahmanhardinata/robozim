//! robozim: Kinematics Subsystem
//! Menghitung kinematika pergerakan robot beroda diferensial dan lengan artikulasi 2-DOF.

const std = @import("std");

pub const Vec2 = struct {
    x: f32,
    y: f32,
};

pub const Vec3 = struct {
    x: f32,
    y: f32,
    z: f32,
};

/// Kinematika Robot Roda Diferensial
pub const DiffDrive = struct {
    wheel_radius: f32 = 0.05, // 5 cm
    track_width: f32 = 0.22,  // 22 cm jarak antar roda kiri dan kanan

    pub const Velocities = struct {
        linear: f32,
        angular: f32,
    };

    /// Konversi kecepatan sudut roda (rad/s) ke kecepatan linier (m/s) dan sudut bodi (rad/s)
    pub fn forward(self: *const DiffDrive, wl: f32, wr: f32) Velocities {
        const v = self.wheel_radius * (wr + wl) * 0.5;
        const omega = self.wheel_radius * (wr - wl) / self.track_width;
        return .{
            .linear = v,
            .angular = omega,
        };
    }

    /// Konversi target kecepatan linier (m/s) dan sudut (rad/s) ke kecepatan roda (rad/s)
    pub fn inverse(self: *const DiffDrive, v: f32, omega: f32) struct { left: f32, right: f32 } {
        const wl = (v - (omega * self.track_width * 0.5)) / self.wheel_radius;
        const wr = (v + (omega * self.track_width * 0.5)) / self.wheel_radius;
        return .{ .left = wl, .right = wr };
    }
};

/// Kinematika Maju Lengan Artikulasi 2-DOF
pub const Arm2DOF = struct {
    l1: f32 = 0.16, // Panjang segmen bahu (16 cm)
    l2: f32 = 0.12, // Panjang segmen lengan bawah / capit (12 cm)
    base_offset_z: f32 = 0.05, // Tinggi titik tumpu bahu dari chassis

    /// Forward Kinematics: Menghitung posisi ujung capit (End-Effector) dari sudut sendi
    pub fn forwardKinematics(self: *const Arm2DOF, theta_shoulder: f32, theta_elbow: f32) Vec3 {
        const total_angle = theta_shoulder + theta_elbow;

        const reach_x = self.l1 * @sin(theta_shoulder) + self.l2 * @sin(total_angle);
        const height_z = self.base_offset_z + self.l1 * @cos(theta_shoulder) + self.l2 * @cos(total_angle);

        return Vec3{
            .x = reach_x,
            .y = 0.0,
            .z = height_z,
        };
    }
};

// ------------------------------------------------------------------ PENGUJIAN UNIT
test "kinematika roda diferensial maju & mundur" {
    const dd = DiffDrive{ .wheel_radius = 0.05, .track_width = 0.20 };

    // Saat kedua roda berputar 10 rad/s -> Robot harus maju lurus 0.5 m/s, rotasi 0 rad/s
    const v_straight = dd.forward(10.0, 10.0);
    try std.testing.expectApproxEqAbs(@as(f32, 0.5), v_straight.linear, 0.001);
    try std.testing.expectApproxEqAbs(@as(f32, 0.0), v_straight.angular, 0.001);

    // Inverse kinematics: Target 0.5 m/s harus mengembalikan roda 10 rad/s
    const wheels = dd.inverse(0.5, 0.0);
    try std.testing.expectApproxEqAbs(@as(f32, 10.0), wheels.left, 0.001);
    try std.testing.expectApproxEqAbs(@as(f32, 10.0), wheels.right, 0.001);
}

test "forward kinematics lengan 2-DOF" {
    const arm = Arm2DOF{ .l1 = 0.16, .l2 = 0.12, .base_offset_z = 0.05 };

    // Saat kedua sendi tegak lurus (0 rad) -> Ujung capit berada di X=0, Z=0.05 + 0.16 + 0.12 = 0.33m
    const ee_up = arm.forwardKinematics(0.0, 0.0);
    try std.testing.expectApproxEqAbs(@as(f32, 0.0), ee_up.x, 0.001);
    try std.testing.expectApproxEqAbs(@as(f32, 0.33), ee_up.z, 0.001);
}
