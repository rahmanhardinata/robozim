//! robozim: WebAssembly Core Physics & Robotics Simulation Engine
//! Target: wasm32-freestanding

const std = @import("std");
const kinematics = @import("kinematics.zig");
const sensors = @import("sensors.zig");

/// Struktur Data Status Robot - Diselaraskan pada memori biner datar (68 Bytes)
/// JavaScript di browser dapat membaca seluruh field ini via Float32Array tanpa overhead JSON.
pub const RobotState = extern struct {
    // 0..2: Posisi & Orientasi Pose 2D di Lantai (Meter & Radian)
    x: f32 = 0.0,
    y: f32 = 0.0,
    theta: f32 = 0.0,

    // 3..4: Kecepatan Badan Aktual
    v_linear: f32 = 0.0,
    v_angular: f32 = 0.0,

    // 5..6: Kecepatan Putar Roda Aktual (rad/s)
    wheel_left_speed: f32 = 0.0,
    wheel_right_speed: f32 = 0.0,

    // 7..10: Sensor Jarak Virtual Raycast (Meter)
    dist_front: f32 = 5.0,
    dist_left: f32 = 5.0,
    dist_right: f32 = 5.0,
    dist_rear: f32 = 5.0,

    // 11..12: Posisi Sudut Sendi Lengan Robotik Aktual (Radian)
    arm_shoulder: f32 = 0.0,
    arm_elbow: f32 = 0.0,

    // 13..14: Target Sudut Sendi yang Diminta Kontroler
    arm_shoulder_target: f32 = 0.0,
    arm_elbow_target: f32 = 0.0,

    // 15..16: Koordinat Ujung Capit (End-Effector) Terhadap Basis Robot (Meter)
    end_effector_x: f32 = 0.0,
    end_effector_z: f32 = 0.28,
};

// Instansi global status simulasi di memori WebAssembly
var state = RobotState{};
var diff_drive = kinematics.DiffDrive{};
var arm_kin = kinematics.Arm2DOF{};
var arena = sensors.Arena{};

// Perintah kecepatan target dari kontroler luar
var cmd_target_left: f32 = 0.0;
var cmd_target_right: f32 = 0.0;

// ------------------------------------------------------------------ WASM C-ABI EXPORTS

/// Mengembalikan alamat pointer memori struktur `RobotState` ke JavaScript
export fn getStatePtr() *RobotState {
    return &state;
}

/// Reset posisi robot ke koordinat tertentu
export fn resetRobot(x: f32, y: f32, theta: f32) void {
    state.x = x;
    state.y = y;
    state.theta = theta;
    state.v_linear = 0.0;
    state.v_angular = 0.0;
    state.wheel_left_speed = 0.0;
    state.wheel_right_speed = 0.0;
    cmd_target_left = 0.0;
    cmd_target_right = 0.0;
}

/// Atur kecepatan target roda kiri & kanan (rad/s)
export fn setWheelSpeeds(wl: f32, wr: f32) void {
    cmd_target_left = wl;
    cmd_target_right = wr;
}

/// Atur kecepatan bodi (linear m/s, angular rad/s)
export fn setDrive(v_linear: f32, v_angular: f32) void {
    const wheels = diff_drive.inverse(v_linear, v_angular);
    cmd_target_left = wheels.left;
    cmd_target_right = wheels.right;
}

/// Atur target sudut sendi lengan artikulasi (radian)
export fn setArmJoints(shoulder_rad: f32, elbow_rad: f32) void {
    // Batas proteksi rentang gerakan sendi (joint limits)
    state.arm_shoulder_target = std.math.clamp(shoulder_rad, -1.57, 1.57);
    state.arm_elbow_target = std.math.clamp(elbow_rad, -2.2, 2.2);
}

/// Langkah Integrasi Fisika & Sensor (Dipanggil tiap frame render, misal dt = 0.016s)
export fn step(dt: f32) void {
    const clamped_dt = std.math.clamp(dt, 0.001, 0.05);

    // 1. Dinamika Torsi Motor Roda (Respons LPF Orde 1)
    const motor_response_rate: f32 = 12.0; // Respon motor ~80ms
    state.wheel_left_speed += (cmd_target_left - state.wheel_left_speed) * motor_response_rate * clamped_dt;
    state.wheel_right_speed += (cmd_target_right - state.wheel_right_speed) * motor_response_rate * clamped_dt;

    // 2. Kinematika Diferensial Maju
    const vel = diff_drive.forward(state.wheel_left_speed, state.wheel_right_speed);
    state.v_linear = vel.linear;
    state.v_angular = vel.angular;

    // 3. Integrasi Euler Posisi dan Orientasi Robot
    state.theta += state.v_angular * clamped_dt;
    // Normalisasi theta ke rentang [-PI, +PI]
    while (state.theta > std.math.pi) state.theta -= 2.0 * std.math.pi;
    while (state.theta < -std.math.pi) state.theta += 2.0 * std.math.pi;

    state.x += state.v_linear * @cos(state.theta) * clamped_dt;
    state.y += state.v_linear * @sin(state.theta) * clamped_dt;

    // 4. Dinamika Sendi Lengan Artikulasi (Interpolasi Kecepatan Halus)
    const arm_speed: f32 = 6.0;
    state.arm_shoulder += (state.arm_shoulder_target - state.arm_shoulder) * arm_speed * clamped_dt;
    state.arm_elbow += (state.arm_elbow_target - state.arm_elbow) * arm_speed * clamped_dt;

    // Hitung posisi ujung capit (Forward Kinematics)
    const ee = arm_kin.forwardKinematics(state.arm_shoulder, state.arm_elbow);
    state.end_effector_x = ee.x;
    state.end_effector_z = ee.z;

    // 5. Raycasting Sensor Jarak Virtual (LiDAR / Sonar)
    const max_range: f32 = 6.0;
    // Depan (0 deg)
    state.dist_front = arena.raycast(state.x, state.y, state.theta, max_range).distance;
    // Kiri (+45 deg / +0.785 rad)
    state.dist_left = arena.raycast(state.x, state.y, state.theta + 0.7854, max_range).distance;
    // Kanan (-45 deg / -0.785 rad)
    state.dist_right = arena.raycast(state.x, state.y, state.theta - 0.7854, max_range).distance;
    // Belakang (180 deg / +3.1415 rad)
    state.dist_rear = arena.raycast(state.x, state.y, state.theta + std.math.pi, max_range).distance;
}
