//! Native test of the virtual hardware (core/src/hardware.zig) on the real robot: how far the
//! encoder odometry drifts from the true pose, the motor dead band, and what the sensor cone sees.
const std = @import("std");
const core = @import("core");
const c = core.mj.c;

const mjb = @embedFile("mobile_robot.mjb");

fn wrapAngle(a: f64) f64 {
    return std.math.atan2(@sin(a), @cos(a));
}

fn report(label: []const u8, sim: *const core.Sim) void {
    const t = sim.pose2d().?;
    const o = sim.odomPose().?;
    std.debug.print("  {s}: truth ({d:6.3},{d:6.3}) yaw {d:7.2} | odometry ({d:6.3},{d:6.3}) yaw {d:7.2} | error {d:.3} m, {d:.2} deg\n", .{
        label,                                         t.x,                                      t.y,
        t.yaw * 57.2958,                               o.x,                                      o.y,
        o.yaw * 57.2958,                               std.math.hypot(o.x - t.x, o.y - t.y),     @abs(wrapAngle(o.yaw - t.yaw)) * 57.2958,
    });
}

/// Put the robot at (x, y) facing `yaw`, at rest, and tell the virtual hardware where it is
/// (encoders back to zero, odometry anchored). Used to run each test in clear floor space.
fn place(sim: *core.Sim, x: f64, y: f64, yaw: f64) void {
    const q = sim.data.*.qpos;
    q[0] = x;
    q[1] = y;
    q[3] = @cos(yaw / 2.0); // freejoint quaternion (w, x, y, z): rotation about z
    q[4] = 0;
    q[5] = 0;
    q[6] = @sin(yaw / 2.0);
    for (0..6) |i| sim.data.*.qvel[i] = 0;
    c.mj_forward(sim.model, sim.data);
    _ = sim.setPwm(0, 0);
    sim.step(250); // settle onto the wheels
    const t = sim.pose2d().?;
    sim.hw.?.reset(sim.data, .{ .x = t.x, .y = t.y, .yaw = t.yaw });
}

/// Hold the same PWM on both wheels for `seconds` of simulated time.
fn holdPwm(sim: *core.Sim, l: i32, r: i32, seconds: f64) void {
    const n: usize = @intFromFloat(seconds / sim.timestep());
    for (0..n) |_| {
        _ = sim.setPwm(l, r);
        sim.step(1);
    }
}

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    if (sim.hw == null) return error.NoHardware;

    // --- motors: dead band ---
    std.debug.print("motor dead band:\n", .{});
    sim.step(500);
    const p0 = sim.pose2d().?;
    holdPwm(&sim, 25, 25, 2.0); // 25/255 = 9.8 %: below the 12 % dead band
    const moved_low = sim.pose2d().?.x - p0.x;
    std.debug.print("  PWM 25 for 2 s: moved {d:.3} m (must be ~0)\n", .{moved_low});
    if (@abs(moved_low) > 0.02) return error.DeadBandBroken;
    const p1 = sim.pose2d().?;
    holdPwm(&sim, 150, 150, 2.0);
    const moved_hi = sim.pose2d().?.x - p1.x;
    std.debug.print("  PWM 150 for 2 s: moved {d:.3} m (must be > 0.5)\n", .{moved_hi});
    if (moved_hi < 0.5) return error.MotorsDoNothing;

    // --- odometry vs truth ---
    std.debug.print("odometry (true pose vs the pose estimated from wheel encoders):\n", .{});
    // (the arena's open strip y in [2.9, 3.9], x in [-3.9, 3.9] has nothing to hit)
    _ = sim.setHardware(false, false);
    place(&sim, -3.0, 3.3, 0);
    const start_x = sim.pose2d().?.x;
    holdPwm(&sim, 150, 150, 6.0);
    report("straight, 6 s", &sim);
    const straight_err = blk: {
        const t = sim.pose2d().?;
        const o = sim.odomPose().?;
        break :blk std.math.hypot(o.x - t.x, o.y - t.y);
    };
    const travelled = sim.pose2d().?.x - start_x;

    // spin in place two full turns (truth yaw accumulated so it is not wrapped)
    var yaw_acc: f64 = 0;
    var prev = sim.pose2d().?.yaw;
    var guard: u32 = 0;
    while (yaw_acc < 4.0 * std.math.pi and guard < 60000) : (guard += 1) {
        _ = sim.setPwm(-150, 150);
        sim.step(1);
        const y = sim.pose2d().?.yaw;
        yaw_acc += wrapAngle(y - prev);
        prev = y;
    }
    _ = sim.setPwm(0, 0);
    sim.step(250);
    report("2 full spins", &sim);
    const spin_err = blk: {
        const t = sim.pose2d().?;
        const o = sim.odomPose().?;
        break :blk @abs(wrapAngle(o.yaw - t.yaw)) * 57.2958;
    };

    // a 1.5 m square driven with turns stopped by the TRUE yaw (so only odometry drifts, not the path)
    place(&sim, -3.5, 2.5, 0);
    var heading: f64 = 0;
    for (0..4) |_| {
        const start = sim.pose2d().?;
        var g: u32 = 0;
        while (std.math.hypot(sim.pose2d().?.x - start.x, sim.pose2d().?.y - start.y) < 1.5 and g < 20000) : (g += 1) {
            _ = sim.setPwm(150, 150);
            sim.step(1);
        }
        if (g >= 20000) return error.SquareSideBlocked;
        _ = sim.setPwm(0, 0);
        sim.step(150);
        heading = wrapAngle(heading + std.math.pi / 2.0);
        const yaw_before = sim.pose2d().?.yaw;
        const odo_before = sim.odomPose().?.yaw;
        const ticks_before = [2]i64{ sim.hw.?.ticks_l, sim.hw.?.ticks_r };
        g = 0;
        while (@abs(wrapAngle(heading - sim.pose2d().?.yaw)) > 0.02 and g < 20000) : (g += 1) {
            const dir: i32 = if (wrapAngle(heading - sim.pose2d().?.yaw) > 0) 1 else -1;
            _ = sim.setPwm(-100 * dir, 100 * dir);
            sim.step(1);
        }
        _ = sim.setPwm(0, 0);
        sim.step(150);
        std.debug.print("    turn: truth {d:6.1} deg, odometry {d:6.1} deg, wheel ticks L{d} R{d}, {d} steps\n", .{
            wrapAngle(sim.pose2d().?.yaw - yaw_before) * 57.2958,
            wrapAngle(sim.odomPose().?.yaw - odo_before) * 57.2958,
            sim.hw.?.ticks_l - ticks_before[0],
            sim.hw.?.ticks_r - ticks_before[1],
            g,
        });
    }
    report("square 4 x 1.5 m", &sim);
    const sq = blk: {
        const t = sim.pose2d().?;
        const o = sim.odomPose().?;
        break :blk std.math.hypot(o.x - t.x, o.y - t.y);
    };

    // --- sensor cone: an obstacle that sits off-axis ---
    std.debug.print("sensor cone (robot 0.5 m left of the red box's axis, facing +x; box spans y in [-0.35, 0.35]):\n", .{});
    var cone_ideal: f64 = 0;
    var cone_real: f64 = 0;
    for ([2]bool{ false, true }) |realistic| {
        _ = sim.setHardware(realistic, false);
        sim.reset();
        sim.data.*.qpos[0] = 0.0;
        sim.data.*.qpos[1] = 0.5;
        c.mj_forward(sim.model, sim.data);
        sim.step(25); // one hardware tick
        const front = sim.hw.?.us[0];
        std.debug.print("  {s:9}: front reading {d:.3} m\n", .{ if (realistic) "realistic" else "ideal", front });
        if (realistic) cone_real = front else cone_ideal = front;
    }
    // the cone clips the box's corner (about 1.1 m away); the single ray flies past it to the far wall
    if (cone_real > 1.3 or cone_ideal < 3.0) return error.ConeDoesNotSeeTheCorner;

    std.debug.print("RESULT: straight {d:.2} m -> odometry error {d:.3} m ({d:.2} %); 2 spins -> {d:.2} deg; square -> {d:.3} m\n", .{ travelled, straight_err, 100.0 * straight_err / @max(travelled, 0.01), spin_err, sq });
    // Documented behaviour of dead reckoning on this robot: ~3 % of distance, ~7 % of rotation (wheel slip).
    // Anything much worse than that on a clean straight line or a plain spin means something broke.
    if (straight_err > 0.05 * travelled) return error.OdometryDriftsTooMuchOnAStraightLine;
    if (spin_err > 0.12 * 720.0) return error.OdometryDriftsTooMuchWhenSpinning;
    // The square is NOT asserted: one belokan can slip hard (seen: +65 deg), which is exactly why a real
    // robot cannot navigate by odometry alone. It is printed above for the record.
    std.debug.print("OK: virtual hardware behaves\n", .{});
}
