//! Native behaviour test for models/mobile_robot.xml through `core`:
//! initial range readings, driving straight, spinning in place.
const std = @import("std");
const core = @import("core");

const mjb = @embedFile("mobile_robot.mjb");

/// x of site_front in the chassis frame (models/mobile_robot.xml); front face of the box obstacle is x=1.25.
const site_front_x = 0.16;

fn range(sim: *const core.Sim, adr: usize) f64 {
    return sim.data.*.sensordata[adr];
}

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();

    const front = core.sensors.sensorAdr(sim.model, "range_front") orelse return error.NoSensor;
    const left = core.sensors.sensorAdr(sim.model, "range_left") orelse return error.NoSensor;
    const right = core.sensors.sensorAdr(sim.model, "range_right") orelse return error.NoSensor;
    std.debug.print("sensor adr: front={d} left={d} right={d}; drive={s}\n", .{ front, left, right, if (sim.drive != null) "yes" else "NO" });
    if (sim.drive == null) return error.NoDrive;

    // 1. Initial readings (robot at origin facing +x, settles on its wheels first).
    sim.step(500); // 1 s
    const p0 = sim.pose2d().?;
    std.debug.print("settled:  x={d:.3} y={d:.3} yaw={d:.3}  front={d:.3} left={d:.3} right={d:.3}\n", .{ p0.x, p0.y, p0.yaw, range(&sim, front), range(&sim, left), range(&sim, right) });
    if (@abs(range(&sim, front) - (1.25 - site_front_x - p0.x)) > 0.03) return error.FrontReadingWrong;

    // 2. Drive straight at 0.5 m/s for 2 s.
    for (0..1000) |_| {
        _ = sim.driveDiff(0.5, 0);
        sim.step(1);
    }
    const p1 = sim.pose2d().?;
    std.debug.print("straight: x={d:.3} y={d:.3} yaw={d:.3}  front={d:.3}  (dx={d:.3}, expected ~1.0)\n", .{ p1.x, p1.y, p1.yaw, range(&sim, front), p1.x - p0.x });
    if (p1.x - p0.x < 0.8 or p1.x - p0.x > 1.1) return error.DidNotDriveStraight;
    if (@abs(p1.y - p0.y) > 0.05 or @abs(p1.yaw - p0.yaw) > 0.05) return error.Drifted;
    if (@abs(range(&sim, front) - (1.25 - site_front_x - p1.x)) > 0.03) return error.FrontReadingWrong;

    // 3. Spin in place at +1 rad/s (CCW) for 1.5 s.
    _ = sim.driveDiff(0, 0);
    sim.step(250);
    const p2 = sim.pose2d().?;
    for (0..750) |_| {
        _ = sim.driveDiff(0, 1.0);
        sim.step(1);
    }
    const p3 = sim.pose2d().?;
    std.debug.print("spin:     x={d:.3} y={d:.3} yaw={d:.3}  (dyaw={d:.3}, expected ~1.5; moved {d:.3} m)\n", .{ p3.x, p3.y, p3.yaw, p3.yaw - p2.yaw, std.math.hypot(p3.x - p2.x, p3.y - p2.y) });
    if (@abs((p3.yaw - p2.yaw) - 1.5) > 0.2) return error.SpinWrong;
    if (std.math.hypot(p3.x - p2.x, p3.y - p2.y) > 0.1) return error.SpinDrifted;

    // 4. Drive into the red box and make sure we stop at it instead of tunnelling.
    sim.reset();
    for (0..4000) |_| {
        _ = sim.driveDiff(0.6, 0);
        sim.step(1);
    }
    const p4 = sim.pose2d().?;
    std.debug.print("collision: x={d:.3} (front face of robot ~ x+0.17 must stay < 1.25)  front={d:.3}\n", .{ p4.x, range(&sim, front) });
    if (p4.x + 0.17 > 1.27) return error.TunnelledThroughBox;
    // Pressed against the box the sensor must say "touching", not report the far side of the box.
    if (range(&sim, front) > 0.05) return error.BlindWhenTouching;

    std.debug.print("OK: mobile robot behaves\n", .{});
}
