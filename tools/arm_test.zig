//! Native pick-and-place test for models/arm.xml: the 3-DOF arm with a 2-finger gripper picks a 6 cm box
//! off the table, swings it round and puts it down on the green mark. Judged by the PHYSICS (where the box
//! really ends up), not by what was commanded.
const std = @import("std");
const core = @import("core");
const c = core.mj.c;

const mjb = @embedFile("arm.mjb");

// Geometry of models/arm.xml
const shoulder_z = 0.50; // height of the shoulder pitch axis
const l1 = 0.30; // upper arm
const l2 = 0.30; // forearm
const pad_below_wrist = 0.08; // gripper pad centre, measured down the (hanging) hand
const table_top = 0.20;
const box_half = 0.03;

const Pose = struct { yaw: f64, shoulder: f64, elbow: f64, grip: f64 };

/// Inverse kinematics: joint angles that put the middle of the gripper pads at radius `r` from the arm's
/// axis and height `z`, elbow-down. The hand hangs perpendicular to the forearm, so the pad sits
/// `pad_below_wrist` from the wrist along (sin phi, -cos phi) where phi is the forearm's pitch.
fn ik(r: f64, z: f64) !struct { shoulder: f64, elbow: f64 } {
    var phi: f64 = 0;
    var th1: f64 = 0;
    var th2: f64 = 0;
    for (0..8) |_| {
        const wr = r - pad_below_wrist * @sin(phi);
        const wz = z + pad_below_wrist * @cos(phi) - shoulder_z;
        const d = std.math.hypot(wr, wz);
        if (d > l1 + l2 - 1e-6 or d < @abs(l1 - l2) + 1e-6) return error.OutOfReach;
        const cos_e = (d * d - l1 * l1 - l2 * l2) / (2 * l1 * l2);
        th2 = std.math.acos(std.math.clamp(cos_e, -1, 1)); // elbow-down
        th1 = std.math.atan2(wz, wr) - std.math.atan2(l2 * @sin(th2), l1 + l2 * @cos(th2));
        phi = th1 + th2;
    }
    return .{ .shoulder = th1, .elbow = th2 };
}

fn poseAt(yaw: f64, r: f64, z: f64, grip: f64) !Pose {
    const a = try ik(r, z);
    return .{ .yaw = yaw, .shoulder = a.shoulder, .elbow = a.elbow, .grip = grip };
}

const Rig = struct {
    sim: core.Sim,
    ids: [4]usize,
    box: usize,
    cur: Pose,

    fn init() !Rig {
        const sim = try core.Sim.init(mjb);
        const names = [4][:0]const u8{ "shoulder_yaw", "shoulder_pitch", "elbow", "gripper" };
        var ids: [4]usize = undefined;
        for (names, 0..) |n, i| ids[i] = core.mj.nameToId(sim.model, c.mjOBJ_ACTUATOR, n) orelse return error.NoActuator;
        const box = core.mj.nameToId(sim.model, c.mjOBJ_BODY, "box") orelse return error.NoBox;
        return .{ .sim = sim, .ids = ids, .box = box, .cur = .{ .yaw = 0, .shoulder = 0, .elbow = 0, .grip = 0 } };
    }

    fn command(self: *Rig, p: Pose) void {
        const ctrl = self.sim.data.*.ctrl;
        ctrl[self.ids[0]] = p.yaw;
        ctrl[self.ids[1]] = p.shoulder;
        ctrl[self.ids[2]] = p.elbow;
        ctrl[self.ids[3]] = p.grip;
    }

    /// Move smoothly (cosine ease) from the current command to `to` over `seconds`.
    fn moveTo(self: *Rig, to: Pose, seconds: f64) void {
        const n: usize = @intFromFloat(seconds / self.sim.timestep());
        const from = self.cur;
        for (0..n) |i| {
            const t = @as(f64, @floatFromInt(i + 1)) / @as(f64, @floatFromInt(n));
            const s = 0.5 - 0.5 * @cos(std.math.pi * t);
            self.command(.{
                .yaw = from.yaw + (to.yaw - from.yaw) * s,
                .shoulder = from.shoulder + (to.shoulder - from.shoulder) * s,
                .elbow = from.elbow + (to.elbow - from.elbow) * s,
                .grip = from.grip + (to.grip - from.grip) * s,
            });
            self.sim.step(1);
        }
        self.cur = to;
    }

    fn boxPos(self: *const Rig) [3]f64 {
        const p = self.sim.data.*.xpos[3 * self.box ..][0..3];
        return .{ p[0], p[1], p[2] };
    }

    fn gripperClosure(self: *const Rig) f64 {
        return self.sim.data.*.actuator_length[self.ids[3]];
    }
};

fn show(label: []const u8, rig: *const Rig) void {
    const b = rig.boxPos();
    std.debug.print("  {s:30} box ({d:6.3},{d:6.3},{d:6.3})  fingers closed {d:.3} m\n", .{ label, b[0], b[1], b[2], rig.gripperClosure() });
    const gl = core.mj.nameToId(rig.sim.model, c.mjOBJ_GEOM, "pad_l").?;
    const gr = core.mj.nameToId(rig.sim.model, c.mjOBJ_GEOM, "pad_r").?;
    const pl = rig.sim.data.*.geom_xpos[3 * gl ..][0..3];
    const pr = rig.sim.data.*.geom_xpos[3 * gr ..][0..3];
    const q = rig.sim.data.*.qpos;
    std.debug.print("      pads: left ({d:.3},{d:.3},{d:.3}) right ({d:.3},{d:.3},{d:.3}) | wanted yaw/shoulder/elbow {d:.3}/{d:.3}/{d:.3}, actual {d:.3}/{d:.3}/{d:.3}\n", .{
        pl[0], pl[1], pl[2], pr[0], pr[1], pr[2], rig.cur.yaw, rig.cur.shoulder, rig.cur.elbow, q[7], q[8], q[9],
    });
}

pub fn main() !void {
    var rig = try Rig.init();
    defer rig.sim.deinit();

    const box_rest = rig.boxPos();
    const r_pick = std.math.hypot(box_rest[0], box_rest[1]); // radius of the box from the arm's axis
    const yaw_pick = std.math.atan2(box_rest[1], box_rest[0]);
    const yaw_place = 50.0 * std.math.pi / 180.0;
    const z_grasp = table_top + box_half + 0.015; // pads a little above the box's middle: finger tips stay clear of the table
    const z_hover = 0.40;

    std.debug.print("box at radius {d:.3} m, yaw {d:.1} deg; settling...\n", .{ r_pick, yaw_pick * 57.2958 });
    rig.command(try poseAt(yaw_pick, r_pick, z_hover, 0));
    rig.cur = try poseAt(yaw_pick, r_pick, z_hover, 0);
    rig.sim.step(1000);
    const settled = rig.boxPos();
    show("box before touching it", &rig);
    if (@abs(settled[2] - (table_top + box_half)) > 0.005) return error.BoxNotRestingOnTable;

    rig.moveTo(try poseAt(yaw_pick, r_pick, z_hover, 0), 1.0);
    rig.moveTo(try poseAt(yaw_pick, r_pick, z_grasp, 0), 1.5);
    show("lowered around the box", &rig);
    const touched = rig.boxPos();
    if (std.math.hypot(touched[0] - box_rest[0], touched[1] - box_rest[1]) > 0.02) return error.FingersKnockedTheBox;

    rig.moveTo(try poseAt(yaw_pick, r_pick, z_grasp, 0.03), 1.0);
    rig.sim.step(250);
    show("gripper closed", &rig);
    const closure = rig.gripperClosure();
    // box is 6 cm wide, pads' inner faces start 4.7 cm from the centre line -> the fingers stop at 0.017 m each
    if (closure < 0.010 or closure > 0.025) return error.NotHoldingTheBox;

    rig.moveTo(try poseAt(yaw_pick, r_pick, z_hover, 0.03), 1.5);
    show("lifted", &rig);
    const lifted = rig.boxPos();
    const rise = lifted[2] - settled[2];
    std.debug.print("    -> the box rose {d:.3} m with the hand\n", .{rise});
    if (rise < 0.12) return error.BoxNotLifted;

    rig.moveTo(try poseAt(yaw_place, r_pick, z_hover, 0.03), 2.0);
    show("swung to the green mark", &rig);
    const swung = rig.boxPos();
    const want_x = r_pick * @cos(yaw_place);
    const want_y = r_pick * @sin(yaw_place);
    if (std.math.hypot(swung[0] - want_x, swung[1] - want_y) > 0.05 or swung[2] < settled[2] + 0.10) return error.BoxLostInTransit;

    rig.moveTo(try poseAt(yaw_place, r_pick, z_grasp, 0.03), 1.5);
    rig.moveTo(try poseAt(yaw_place, r_pick, z_grasp, 0.0), 1.0);
    rig.sim.step(250);
    show("put down and released", &rig);
    rig.moveTo(try poseAt(yaw_place, r_pick, z_hover, 0.0), 1.5);
    rig.sim.step(500);
    show("hand withdrawn", &rig);

    const end = rig.boxPos();
    const off = std.math.hypot(end[0] - want_x, end[1] - want_y);
    std.debug.print("RESULT: box ended {d:.3} m from the green mark (centre z {d:.3}, resting height {d:.3})\n", .{ off, end[2], table_top + box_half });
    if (off > 0.04) return error.BoxNotPlacedOnTheMark;
    if (@abs(end[2] - (table_top + box_half)) > 0.01) return error.BoxNotRestingOnTheTable;
    std.debug.print("OK: the arm picked the box up, carried it and put it down\n", .{});
}
