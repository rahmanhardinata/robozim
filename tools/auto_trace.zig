//! Debug trace of the autopilot: replays the autotest's click sequence, then prints pose, state
//! and ranges every 3 s while heading for the last goal. Not part of the product.
const std = @import("std");
const core = @import("core");
const mjb = @embedFile("mobile_robot.mjb");

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    sim.step(500);
    _ = sim.setMode(.auto);
    // Finish the patrol laps first (same as autotest), then the first four clicks.
    while (sim.auto.?.nav.waypoint.reached < 12) sim.step(25);
    const pre = [_][2]f64{ .{ 3.0, 0.0 }, .{ -3.5, 3.0 }, .{ 3.5, -3.0 }, .{ -2.0, -3.5 }, .{ 1.0, 3.5 } };
    for (pre) |g| {
        const before = sim.auto.?.nav.waypoint.reached;
        sim.auto.?.nav.waypoint.setClick(g[0], g[1]);
        const t_end = sim.time() + 150;
        while (sim.auto.?.nav.waypoint.reached == before and sim.time() < t_end) sim.step(25);
    }
    const goal = [2]f64{ -3.8, 0.0 };
    sim.auto.?.nav.waypoint.setClick(goal[0], goal[1]);
    const t0 = sim.time();
    var next: f64 = 0.0;
    while (sim.time() - t0 < 100) {
        sim.step(25);
        if (sim.time() - t0 >= next) {
            next += 4.0;
            const p = sim.pose2d().?;
            const a = sim.auto.?;
            const sd = sim.data.*.sensordata;
            std.debug.print("t+{d:4.0} pose=({d:5.2},{d:5.2}) yaw={d:6.1} {s:7} F={d:.2} L={d:.2} R={d:.2} turn={d:.0} dist_goal={d:.2}\n", .{ sim.time() - t0, p.x, p.y, p.yaw * 57.2958, @tagName(a.nav.waypoint.state), sd[a.front], sd[a.left], sd[a.right], a.nav.waypoint.turn_dir, std.math.hypot(p.x - goal[0], p.y - goal[1]) });
        }
    }
}
