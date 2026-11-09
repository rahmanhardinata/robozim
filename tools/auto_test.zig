//! Native integration test of the autopilot (core/src/autopilot.zig) driving the real
//! MuJoCo robot through the arena of models/mobile_robot.xml.
const std = @import("std");
const core = @import("core");

const hw_options = @import("hw_options");

const mjb = @embedFile("mobile_robot.mjb");

const Run = struct { reached: u32, skipped: u32, t: f64, collided_ticks: u32 };

/// Step the sim until `want_reached` waypoints are reached or `max_s` of simulated time passes.
fn runUntil(sim: *core.Sim, want_reached: u32, max_s: f64, log: bool) Run {
    var last_reached = sim.auto.?.nav.waypoint.reached;
    var stuck_ticks: u32 = 0;
    while (sim.time() < max_s) {
        sim.step(25); // one control tick
        const ap = &sim.auto.?.nav.waypoint;
        if (log and ap.reached != last_reached) {
            const p = sim.pose2d().?;
            std.debug.print("  t={d:6.1}s reached #{d} at ({d:.2},{d:.2})  skipped={d}\n", .{ sim.time(), ap.reached, p.x, p.y, ap.skipped });
        }
        last_reached = ap.reached;
        if (ap.reached >= want_reached) break;
        // contacts involving the chassis are fine (touching); count ticks pinned against something
        if (sim.data.*.ncon > 6) stuck_ticks += 1;
    }
    const ap = sim.auto.?.nav.waypoint;
    return .{ .reached = ap.reached, .skipped = ap.skipped, .t = sim.time(), .collided_ticks = stuck_ticks };
}

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    if (sim.auto == null) return error.NoAutopilot;
    if (!sim.setHardware(hw_options.realistic, hw_options.odometry)) return error.NoHardware;
    std.debug.print("sensors: {s}, pose source: {s}\n", .{ if (hw_options.realistic) "REALISTIC (cone, noise, 1 cm, min range)" else "ideal", if (hw_options.odometry) "ODOMETRY (drifts)" else "true pose" });
    std.debug.print("patrol route: {d} points, ctrl every {d} steps\n", .{ sim.auto.?.nav.waypoint.patrol.len / 2, sim.ctrl_every });

    // 1. Patrol: two full laps of the 5-point route.
    sim.step(500);
    if (!sim.setMode(.auto)) return error.CannotEnterAuto;
    std.debug.print("patrol (2 laps = 12 waypoints):\n", .{});
    const r1 = runUntil(&sim, 12, 600, true);
    std.debug.print("  -> reached={d} skipped={d} in {d:.1}s simulated\n", .{ r1.reached, r1.skipped, r1.t });
    if (r1.reached < 12 or r1.skipped > 0) return error.PatrolFailed;

    // 2. Clicked goals scattered around the arena (including ones behind obstacles).
    //    `reachable = false` marks a KNOWN LIMITATION: the reactive autopilot has no map and no
    //    memory, so it cannot leave a U-shaped trap. (-3.8, 0) sits behind the pocket formed by the
    //    reactor, the west barricade and the blue crate; the way in is round the north of the reactor.
    //    For those the test requires a graceful failure: the goal is abandoned and patrol resumes.
    const Goal = struct { x: f64, y: f64, reachable: bool };
    const goals = [_]Goal{
        .{ .x = 3.0, .y = 0.0, .reachable = true },
        .{ .x = -3.5, .y = 3.0, .reachable = true },
        .{ .x = 3.5, .y = -3.0, .reachable = true },
        .{ .x = -2.0, .y = -3.5, .reachable = true },
        .{ .x = 1.0, .y = 3.5, .reachable = true }, // beside the partition (goal closer than the obstacle)
        .{ .x = -3.8, .y = 0.0, .reachable = false }, // known U-trap
    };
    var unexpected: u32 = 0;
    for (goals) |g| {
        const before = sim.auto.?.nav.waypoint.reached;
        const skipped_before = sim.auto.?.nav.waypoint.skipped;
        const t0 = sim.time();
        sim.auto.?.nav.waypoint.setClick(g.x, g.y);
        const r = runUntil(&sim, before + 1, sim.time() + 150, false);
        const p = sim.pose2d().?;
        const d = std.math.hypot(p.x - g.x, p.y - g.y);
        // Success = reached the CLICKED point itself: not skipped by the timeout, and standing on it.
        const reached = r.reached > before and r.skipped == skipped_before and d < 0.3;
        const verdict = if (reached) "REACHED" else if (r.skipped > skipped_before) "ABANDONED (timeout)" else "FAILED";
        std.debug.print("click ({d:5.1},{d:5.1}): {s} after {d:5.1}s, {d:.2} m from goal{s}\n", .{ g.x, g.y, verdict, r.t - t0, d, if (g.reachable) "" else "   [known limitation]" });
        if (g.reachable and !reached) unexpected += 1;
        if (!g.reachable) {
            if (reached) std.debug.print("  note: the known-limitation goal now succeeds; update this test.\n", .{});
            // Graceful failure: the goal was dropped and the patrol went on.
            if (!reached and (r.skipped == skipped_before or sim.auto.?.nav.waypoint.click != null)) unexpected += 1;
        }
    }
    if (unexpected > 0) {
        std.debug.print("FAILED: {d} unexpected result(s)\n", .{unexpected});
        return error.UnexpectedResult;
    }
    std.debug.print("OK: patrol completes; 5/5 reachable click goals reached; the known U-trap fails gracefully\n", .{});
}
