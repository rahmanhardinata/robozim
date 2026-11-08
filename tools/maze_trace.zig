//! Debug trace of the maze solver around one moment: pose, state and the ring readings every tick.
//! Not part of the product. Window and model are set by the constants below.
const std = @import("std");
const core = @import("core");

const mjb = @embedFile("maze.mjb");
const t_from: f64 = 92.0;
const t_to: f64 = 118.0;

pub fn main() !void {
    var sim = try core.Sim.init(mjb);
    defer sim.deinit();
    sim.step(500);
    _ = sim.setMode(.auto);
    const t0 = sim.time();
    const a = sim.auto.?;
    while (sim.time() - t0 < t_to) {
        sim.step(25);
        const t = sim.time() - t0;
        if (t < t_from) continue;
        const p = sim.pose2d().?;
        const sd = sim.data.*.sensordata;
        std.debug.print("t={d:6.2} ({d:5.2},{d:5.2}) yaw={d:6.1} st={d} f={d:.2} fl={d:.2} l={d:.2} bl={d:.2} b={d:.2} br={d:.2} r={d:.2} fr={d:.2}\n", .{
            t, p.x, p.y, p.yaw * 57.2958, sim.autoStateCode().?,
            sd[a.ring[0]], sd[a.ring[1]], sd[a.ring[2]], sd[a.ring[3]], sd[a.ring[4]], sd[a.ring[5]], sd[a.ring[6]], sd[a.ring[7]],
        });
    }
}
