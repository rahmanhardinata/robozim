//! Native end-to-end test of the maze solver: the real robot, the real maze, real physics.
//! Reports solve time, turns, and how long the robot was touching a wall.
const std = @import("std");
const core = @import("core");
const c = core.mj.c;

const hw_options = @import("hw_options");

const mjb = @embedFile("maze.mjb");

/// True if any contact involves a geom named "wall_*" (the floor / markers do not count).
fn touchingWall(sim: *const core.Sim) bool {
    const d = sim.data.*;
    var i: usize = 0;
    while (i < @as(usize, @intCast(d.ncon))) : (i += 1) {
        const con = d.contact[i];
        for ([2]c_int{ con.geom[0], con.geom[1] }) |g| {
            const name = c.mj_id2name(sim.model, c.mjOBJ_GEOM, g);
            if (name != null and std.mem.startsWith(u8, std.mem.span(name), "wall_")) return true;
        }
    }
    return false;
}

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    if (sim.autoKind() != core.AutoKind.maze) return error.NotAMaze;
    if (!sim.setHardware(hw_options.realistic, hw_options.odometry)) return error.NoHardware;
    std.debug.print("sensors: {s}, pose source: {s}\n", .{ if (hw_options.realistic) "REALISTIC" else "ideal", if (hw_options.odometry) "ODOMETRY" else "true pose" });
    const t = sim.autoTarget().?;
    std.debug.print("maze exit at ({d:.1},{d:.1}); ctrl every {d} steps\n", .{ t.x, t.y, sim.ctrl_every });

    sim.step(500); // settle on the wheels
    if (!sim.setMode(.auto)) return error.CannotEnterAuto;
    const t0 = sim.time();
    var wall_ticks: u32 = 0;
    var ticks: u32 = 0;
    var next_report: f64 = 20;
    var last_cell: [2]i32 = .{ -1, -1 };
    var cell_log: u32 = 0;
    const limit: f64 = 900; // simulated seconds
    while (sim.time() - t0 < limit and sim.solvedAt() == null) {
        sim.step(25);
        ticks += 1;
        if (touchingWall(&sim)) wall_ticks += 1;
        // Log every new cell the robot enters (the maze is 7x7 cells of 1 m centred on the origin).
        {
            const q = sim.pose2d().?;
            const cell = [2]i32{ @intFromFloat(@floor(q.x + 3.5)), @intFromFloat(@floor(q.y + 3.5)) };
            if ((cell[0] != last_cell[0] or cell[1] != last_cell[1]) and cell_log < 70) {
                last_cell = cell;
                cell_log += 1;
                std.debug.print("  cell {d:2}: ({d},{d})  t={d:5.1}s  yaw={d:6.1}  state={d}\n", .{ cell_log, cell[0], cell[1], sim.time() - t0, q.yaw * 57.2958, sim.autoStateCode().? });
            }
        }
        if (sim.time() - t0 >= next_report) {
            next_report += 20;
            const p = sim.pose2d().?;
            std.debug.print("  t={d:5.0}s pose=({d:5.2},{d:5.2}) state={d} turns={d} dist_to_exit={d:.2}\n", .{ sim.time() - t0, p.x, p.y, sim.autoStateCode().?, sim.autoTurns(), std.math.hypot(p.x - t.x, p.y - t.y) });
        }
    }
    const p = sim.pose2d().?;
    // The robot's own "solved" flag is not evidence: with an estimated pose it can simply be wrong.
    // Judge by the TRUE position (the simulator knows it; the robot does not).
    if (sim.solvedAt() != null) {
        const off = std.math.hypot(p.x - t.x, p.y - t.y);
        if (off > 0.8) {
            std.debug.print("FALSE SOLVE: the robot believes it reached the exit but is really at ({d:.2},{d:.2}), {d:.2} m away from it\n", .{ p.x, p.y, off });
            return error.FalseSolve;
        }
    }
    if (sim.solvedAt()) |s| {
        std.debug.print("SOLVED at t={d:.1}s: {d} turns, {d} of {d} control ticks touching a wall ({d:.1}%), final ({d:.2},{d:.2})\n", .{ s - t0, sim.autoTurns(), wall_ticks, ticks, 100.0 * @as(f64, @floatFromInt(wall_ticks)) / @as(f64, @floatFromInt(ticks)), p.x, p.y });
        if (wall_ticks * 20 > ticks) return error.TooMuchWallContact; // > 5 % of the time scraping a wall
    } else {
        std.debug.print("NOT SOLVED within {d:.0}s; at ({d:.2},{d:.2}), {d:.2} m from the exit, state={d}, {d} turns\n", .{ limit, p.x, p.y, std.math.hypot(p.x - t.x, p.y - t.y), sim.autoStateCode().?, sim.autoTurns() });
        return error.MazeNotSolved;
    }
}
