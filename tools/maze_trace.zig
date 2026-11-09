//! Debug trace of the maze solver: at every moment it stops to look at the walls, print where the robot
//! REALLY is (truth) next to where it THINKS it is (grid cell count, corrected yaw). Not part of the product.
//! Build options: -Drealistic / -Dodometry (as for mazetest), -Dmaze=<xml relative to the repo>.
const std = @import("std");
const core = @import("core");
const hw_options = @import("hw_options");

const mjb = @embedFile("maze.mjb");
const max_lines: u32 = 70;

fn wrapAngle(a: f64) f64 {
    return std.math.atan2(@sin(a), @cos(a));
}

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    sim.step(500);
    _ = sim.setHardware(hw_options.realistic, hw_options.odometry);
    _ = sim.setMode(.auto);
    const t0 = sim.time();
    var lines: u32 = 0;
    var prev: i32 = -1;
    while (sim.time() - t0 < 600 and lines < max_lines) {
        sim.step(25);
        const st = sim.autoStateCode().?;
        if (st == prev) continue;
        prev = st;
        if (st != 4 and st != 9) continue; // only when it has just stopped to look (or is about to turn around)
        const p = sim.pose2d().?;
        const m = sim.auto.?.nav.maze;
        const cell_x: i32 = @intFromFloat(@floor(p.x + 3.5));
        const cell_y: i32 = @intFromFloat(@floor(p.y + 3.5));
        const gcell_x: i32 = @intFromFloat(@floor(m.gx + 3.5));
        const gcell_y: i32 = @intFromFloat(@floor(m.gy + 3.5));
        const mismatch = if (cell_x != gcell_x or cell_y != gcell_y) "  <-- GRID != TRUTH" else "";
        const yaw_true = p.yaw;
        const yaw_est = wrapAngle(sim.odomPose().?.yaw + m.yaw_bias);
        std.debug.print("t={d:6.1} truth cell ({d},{d}) pos ({d:5.2},{d:5.2}) yaw {d:6.1} | grid cell ({d},{d}) est yaw {d:6.1} (err {d:5.1}) bias {d:5.1}{s}\n", .{
            sim.time() - t0,                 cell_x,  cell_y, p.x, p.y, yaw_true * 57.2958,
            gcell_x,                         gcell_y, yaw_est * 57.2958, wrapAngle(yaw_est - yaw_true) * 57.2958,
            m.yaw_bias * 57.2958,            mismatch,
        });
        if (st == 4 and lines < 6) {
            const us = sim.hw.?.us;
            const rg = core.wallfollow.Ring{ .f = us[0], .fl = us[1], .l = us[2], .bl = us[3], .b = us[4], .br = us[5], .r = us[6], .fr = us[7] };
            std.debug.print("      ring f={d:.2} fl={d:.2} l={d:.2} bl={d:.2} br={d:.2} r={d:.2} fr={d:.2} | diag_angle={d:.1} deg wall_align={} -> wallYaw={any}\n", .{ us[0], us[1], us[2], us[3], us[5], us[6], us[7], m.cfg.diag_angle * 57.2958, m.cfg.wall_align, m.wallYaw(rg) });
        }
        lines += 1;
    }
}
