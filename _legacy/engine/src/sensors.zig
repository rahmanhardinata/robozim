//! robozim: Sensors & Raycasting Subsystem
//! Menghitung jarak sensor virtual (LiDAR / Sonar) terhadap dinding dan rintangan arena.

const std = @import("std");

pub const RaycastHit = struct {
    distance: f32,
    hit_x: f32,
    hit_y: f32,
};

pub const BoxObstacle = struct {
    x: f32,
    y: f32,
    hw: f32, // Setengah lebar (X)
    hh: f32, // Setengah panjang (Y)
};

pub const CylObstacle = struct {
    x: f32,
    y: f32,
    radius: f32,
};

/// Arena rintangan simulasi lengkap (Laboratorium Uji Robotika)
pub const Arena = struct {
    // Batas perimeter luar arena persegi (-bound s.d. +bound)
    bound: f32 = 4.5,

    // Rintangan Berbentuk Kotak / Kontainer / Dinding
    boxes: [5]BoxObstacle = .{
        .{ .x = 1.6, .y = 0.0, .hw = 0.35, .hh = 0.35 },   // Kargo Kotak Merah
        .{ .x = 0.0, .y = -1.8, .hw = 0.70, .hh = 0.25 },  // Balok Pembatas Ungu
        .{ .x = -1.8, .y = -1.3, .hw = 0.50, .hh = 0.35 }, // Kontainer Logistik Biru
        .{ .x = 0.8, .y = 2.0, .hw = 0.20, .hh = 0.70 },   // Dinding Partisi Lab
        .{ .x = -2.6, .y = 0.2, .hw = 0.25, .hh = 0.55 },  // Barikade Lab Barat
    },

    // Rintangan Berbentuk Silinder / Pilar / Drum Reaktor
    cylinders: [4]CylObstacle = .{
        .{ .x = -1.4, .y = 1.4, .radius = 0.40 },  // Reaktor Silinder Oranye
        .{ .x = 2.2, .y = 2.2, .radius = 0.32 },   // Pilar Struktur Timur Laut
        .{ .x = -2.2, .y = -2.2, .radius = 0.32 }, // Pilar Struktur Barat Daya
        .{ .x = 2.2, .y = -1.3, .radius = 0.30 },  // Drum Industri Kuning
    },

    /// Tembakkan sinar virtual dari (rx, ry) dengan sudut ray_angle
    pub fn raycast(self: *const Arena, rx: f32, ry: f32, ray_angle: f32, max_range: f32) RaycastHit {
        const dx = @cos(ray_angle);
        const dy = @sin(ray_angle);

        var dist: f32 = 0.05;
        const step: f32 = 0.035;

        while (dist < max_range) : (dist += step) {
            const px = rx + dx * dist;
            const py = ry + dy * dist;

            // 1. Cek tabrakan perimeter dinding luar arena
            if (px <= -self.bound or px >= self.bound or py <= -self.bound or py >= self.bound) {
                return .{ .distance = dist, .hit_x = px, .hit_y = py };
            }

            // 2. Cek tabrakan dengan seluruh kotak / balok rintangan
            for (&self.boxes) |b| {
                if (@abs(px - b.x) <= b.hw and @abs(py - b.y) <= b.hh) {
                    return .{ .distance = dist, .hit_x = px, .hit_y = py };
                }
            }

            // 3. Cek tabrakan dengan seluruh silinder / pilar
            for (&self.cylinders) |c| {
                const c_dx = px - c.x;
                const c_dy = py - c.y;
                if ((c_dx * c_dx + c_dy * c_dy) <= (c.radius * c.radius)) {
                    return .{ .distance = dist, .hit_x = px, .hit_y = py };
                }
            }
        }

        return .{
            .distance = max_range,
            .hit_x = rx + dx * max_range,
            .hit_y = ry + dy * max_range,
        };
    }
};

// ------------------------------------------------------------------ PENGUJIAN UNIT
test "raycast sensor tabrakan dinding luar arena" {
    const arena = Arena{ .bound = 4.5 };
    // Tembakkan sinar ke arah utara / atas (angle = pi / 2) menuju dinding y = 4.5
    const hit = arena.raycast(0.0, 0.0, std.math.pi / 2.0, 6.0);
    // Dinding berada di y = 4.5, jarak dari (0, 0) harus ~4.5 meter
    try std.testing.expectApproxEqAbs(@as(f32, 4.5), hit.distance, 0.05);
}

test "raycast sensor tabrakan kotak rintangan" {
    const arena = Arena{};
    // Kotak 1 berada di x = 1.6, y = 0.0, hw = 0.35 (sisi depan kotak di x = 1.6 - 0.35 = 1.25)
    // Tembakkan sinar dari (0, 0) ke arah kotak (angle = 0)
    const hit = arena.raycast(0.0, 0.0, 0.0, 5.0);
    try std.testing.expect(hit.distance <= 1.30);
    try std.testing.expect(hit.distance >= 1.20);
}
