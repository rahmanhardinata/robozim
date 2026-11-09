//! Virtual hardware: what a microcontroller would actually get from the robot, not what physics knows.
//!
//!   ultrasonic  a cone of rays (nearest echo wins), minimum range, noise, 1 cm resolution, 20 Hz,
//!               "no echo" beyond the maximum range            (like an HC-SR04)
//!   encoders    integer ticks per wheel revolution
//!   odometry    pose ESTIMATED from the ticks (dead reckoning), so it drifts like the real thing
//!   motors      PWM duty -> wheel speed with a dead band        (see actuators.zig)
//!
//! Two profiles: `ideal` returns exactly what the MuJoCo rangefinder returned before this module
//! existed (one perfect ray, no noise), so older behaviour and tests are unchanged; `realistic`
//! turns the imperfections on. Noise comes from a seeded generator, so runs are reproducible.
const std = @import("std");
const mj = @import("mj.zig");
const c = mj.c;
const sensors = @import("sensors.zig");

/// Ultrasonic sensors sit in 8 fixed "slots", one every 45 degrees counter-clockwise from the front.
pub const slots = 8;
pub const sensor_names = [slots][:0]const u8{
    "range_front",      "range_left",       "range_left90",   "range_rear_left",
    "range_rear",       "range_rear_right", "range_right90",  "range_right",
};
pub const site_names = [slots][:0]const u8{
    "site_front",       "site_left",        "site_left90",    "site_rear_left",
    "site_rear",        "site_rear_right",  "site_right90",   "site_right",
};

pub const Profile = enum(i32) { ideal = 0, realistic = 1 };

pub const UltrasonicCfg = struct {
    /// Closer than this the sensor cannot tell (reads this value).
    min_range: f64 = 0,
    /// Beyond this there is no echo: the reading is exactly this value.
    max_range: f64,
    /// Half-angle of the cone (degrees) and how many rays sample it.
    cone_half_deg: f64 = 0,
    n_rays: u32 = 1,
    /// Gaussian noise: sigma = noise_abs + noise_rel * distance (metres).
    noise_abs: f64 = 0,
    noise_rel: f64 = 0,
    /// Readings are rounded to a multiple of this (metres); 0 = continuous.
    resolution: f64 = 0,
    /// Probability that an echo is missed (reads max_range).
    dropout: f64 = 0,
};

pub const max_rays = 9;

pub fn ultrasonicProfile(p: Profile, max_range: f64) UltrasonicCfg {
    return switch (p) {
        .ideal => .{ .max_range = max_range },
        // HC-SR04 datasheet: 2 cm .. 4 m, ~15 degree cone, +-3 mm; typical sketches print whole cm.
        .realistic => .{
            .min_range = 0.02,
            .max_range = max_range,
            .cone_half_deg = 15,
            .n_rays = 5,
            .noise_abs = 0.003,
            .noise_rel = 0.002,
            .resolution = 0.01,
            .dropout = 0.0,
        },
    };
}

/// Small seeded generator (xoshiro) with a Gaussian.
pub const Rng = struct {
    prng: std.Random.DefaultPrng,

    pub fn init(seed: u64) Rng {
        return .{ .prng = std.Random.DefaultPrng.init(seed) };
    }
    pub fn uniform(self: *Rng) f64 {
        return self.prng.random().float(f64);
    }
    pub fn normal(self: *Rng) f64 {
        return self.prng.random().floatNorm(f64);
    }
};

/// Angles (radians) of the rays across the cone, evenly spaced from -half to +half.
pub fn coneAngles(cfg: UltrasonicCfg, out: []f64) []f64 {
    const n: usize = @min(@as(usize, cfg.n_rays), out.len);
    if (n <= 1) {
        out[0] = 0;
        return out[0..1];
    }
    const half = std.math.degreesToRadians(cfg.cone_half_deg);
    for (0..n) |i| {
        const t = @as(f64, @floatFromInt(i)) / @as(f64, @floatFromInt(n - 1));
        out[i] = -half + 2 * half * t;
    }
    return out[0..n];
}

/// Turn the true distances of the cone's rays (negative = that ray hit nothing) into one reading.
pub fn measure(cfg: UltrasonicCfg, rng: *Rng, ray_dists: []const f64) f64 {
    // The first echo to come back is the nearest surface anywhere in the cone.
    var nearest: f64 = std.math.inf(f64);
    for (ray_dists) |d| {
        if (d >= 0 and d < nearest) nearest = d;
    }
    if (!std.math.isFinite(nearest) or nearest >= cfg.max_range) return cfg.max_range; // no echo
    if (cfg.dropout > 0 and rng.uniform() < cfg.dropout) return cfg.max_range;
    var d = @max(nearest, cfg.min_range);
    if (cfg.noise_abs > 0 or cfg.noise_rel > 0) d += rng.normal() * (cfg.noise_abs + cfg.noise_rel * d);
    d = std.math.clamp(d, cfg.min_range, cfg.max_range);
    if (cfg.resolution > 0) d = @min(@round(d / cfg.resolution) * cfg.resolution, cfg.max_range);
    return d;
}

// --- encoders and odometry ---------------------------------------------------------------

pub fn ticksFromAngle(angle: f64, ticks_per_rev: f64) i64 {
    return @intFromFloat(@floor(angle / (2.0 * std.math.pi) * ticks_per_rev));
}

/// Dead-reckoned pose from the wheels' travelled distances.
pub const Odometry = struct {
    x: f64 = 0,
    y: f64 = 0,
    yaw: f64 = 0,

    /// `dl`, `dr`: distance (m) each wheel rolled since the last call; `track`: wheel separation (m).
    pub fn update(self: *Odometry, dl: f64, dr: f64, track: f64) void {
        const ds = (dl + dr) / 2.0;
        const dth = (dr - dl) / track;
        self.x += ds * @cos(self.yaw + dth / 2.0); // midpoint rule
        self.y += ds * @sin(self.yaw + dth / 2.0);
        self.yaw = std.math.atan2(@sin(self.yaw + dth), @cos(self.yaw + dth));
    }
};

pub const Pose = struct { x: f64, y: f64, yaw: f64 };

pub const Hardware = struct {
    profile: Profile = .ideal,
    ucfg: UltrasonicCfg,
    rng: Rng,
    seed: u64 = 20240607,
    max_range: f64,
    base_body: usize,

    /// Per slot: the site the sensor sits on, or null if the model lacks that sensor.
    site: [slots]?usize = @splat(null),
    /// Last reading per slot (metres); -1 where the model has no sensor.
    us: [slots]f64 = @splat(-1),

    // encoders / odometry
    qadr_l: usize,
    qadr_r: usize,
    ticks_per_rev: f64 = 360,
    radius: f64,
    track: f64,
    q0_l: f64 = 0,
    q0_r: f64 = 0,
    ticks_l: i64 = 0,
    ticks_r: i64 = 0,
    odom: Odometry = .{},

    /// Null unless the model has the base body, both wheel joints and at least front/left/right sensors.
    pub fn init(m: *const c.mjModel, d: *c.mjData, base_body: usize, radius: f64, track: f64, max_range: f64, start: Pose) ?Hardware {
        const jl = mj.nameToId(m, c.mjOBJ_JOINT, "wheel_l_joint") orelse return null;
        const jr = mj.nameToId(m, c.mjOBJ_JOINT, "wheel_r_joint") orelse return null;
        var hw = Hardware{
            .ucfg = ultrasonicProfile(.ideal, max_range),
            .rng = Rng.init(20240607),
            .max_range = max_range,
            .base_body = base_body,
            .qadr_l = @intCast(m.jnt_qposadr[jl]),
            .qadr_r = @intCast(m.jnt_qposadr[jr]),
            .radius = radius,
            .track = track,
        };
        var found: usize = 0;
        for (0..slots) |i| {
            if (sensors.sensorAdr(m, sensor_names[i]) != null) {
                if (sensors.siteId(m, site_names[i])) |sid| {
                    hw.site[i] = sid;
                    found += 1;
                }
            }
        }
        // the three the arena robot has: front (0), front-left (1), front-right (7)
        if (hw.site[0] == null or hw.site[1] == null or hw.site[7] == null) return null;
        hw.reset(d, start);
        return hw;
    }

    pub fn setProfile(self: *Hardware, p: Profile) void {
        self.profile = p;
        self.ucfg = ultrasonicProfile(p, self.max_range);
    }

    /// Start of a run: reseed the noise, zero the encoders, and tell the odometry where we are.
    pub fn reset(self: *Hardware, d: *const c.mjData, start: Pose) void {
        self.rng = Rng.init(self.seed);
        self.q0_l = d.qpos[self.qadr_l];
        self.q0_r = d.qpos[self.qadr_r];
        self.ticks_l = 0;
        self.ticks_r = 0;
        self.odom = .{ .x = start.x, .y = start.y, .yaw = start.yaw };
    }

    /// Re-anchor the odometry on a known pose (when it is switched on mid-run).
    pub fn setOdometry(self: *Hardware, p: Pose) void {
        self.odom = .{ .x = p.x, .y = p.y, .yaw = p.yaw };
    }

    pub fn odomPose(self: *const Hardware) Pose {
        return .{ .x = self.odom.x, .y = self.odom.y, .yaw = self.odom.yaw };
    }

    /// One hardware tick (20 Hz of simulated time): sample every sensor, read the encoders, update odometry.
    pub fn tick(self: *Hardware, m: *const c.mjModel, d: *c.mjData) void {
        self.sampleUltrasonic(m, d);
        self.readEncoders(d);
    }

    fn sampleUltrasonic(self: *Hardware, m: *const c.mjModel, d: *c.mjData) void {
        var ang_buf: [max_rays]f64 = undefined;
        const angles = coneAngles(self.ucfg, &ang_buf);
        var vec: [max_rays * 3]f64 = undefined;
        var dist: [max_rays]f64 = undefined;
        for (0..slots) |i| {
            const sid = self.site[i] orelse continue;
            const pnt = d.site_xpos[3 * sid ..][0..3];
            const R = d.site_xmat[9 * sid ..][0..9];
            // The ray runs along the site's +z axis (3rd column of its rotation matrix).
            const dx = R[2];
            const dy = R[5];
            const dz = R[8];
            for (angles, 0..) |a, k| {
                // fan the rays out in the horizontal plane (the robot is planar)
                vec[3 * k] = dx * @cos(a) - dy * @sin(a);
                vec[3 * k + 1] = dx * @sin(a) + dy * @cos(a);
                vec[3 * k + 2] = dz;
            }
            c.mj_multiRay(m, d, pnt, &vec, null, true, @intCast(self.base_body), null, &dist, null, @intCast(angles.len), self.max_range);
            self.us[i] = measure(self.ucfg, &self.rng, dist[0..angles.len]);
        }
    }

    fn readEncoders(self: *Hardware, d: *const c.mjData) void {
        const tl = ticksFromAngle(d.qpos[self.qadr_l] - self.q0_l, self.ticks_per_rev);
        const tr = ticksFromAngle(d.qpos[self.qadr_r] - self.q0_r, self.ticks_per_rev);
        const per_tick = 2.0 * std.math.pi * self.radius / self.ticks_per_rev; // metres of rolling per tick
        self.odom.update(@as(f64, @floatFromInt(tl - self.ticks_l)) * per_tick, @as(f64, @floatFromInt(tr - self.ticks_r)) * per_tick, self.track);
        self.ticks_l = tl;
        self.ticks_r = tr;
    }
};

// ---------------------------------------------------------------------------------------

test "no echo: nothing in range reads exactly max_range" {
    var rng = Rng.init(1);
    const cfg = ultrasonicProfile(.realistic, 3.0);
    try std.testing.expectEqual(@as(f64, 3.0), measure(cfg, &rng, &.{ -1, -1, -1 }));
    try std.testing.expectEqual(@as(f64, 3.0), measure(cfg, &rng, &.{ 3.4, -1 })); // beyond range
}

test "the cone reports the NEAREST echo of any of its rays" {
    var rng = Rng.init(1);
    var cfg = ultrasonicProfile(.ideal, 3.0);
    cfg.n_rays = 5;
    cfg.cone_half_deg = 15;
    // only one off-axis ray hits something close; a single centre ray would have said 2.0
    try std.testing.expectApproxEqAbs(@as(f64, 0.8), measure(cfg, &rng, &.{ 0.8, 2.0, 2.0, -1, 2.0 }), 1e-12);
}

test "ideal profile is the raw ray, untouched" {
    var rng = Rng.init(1);
    const cfg = ultrasonicProfile(.ideal, 6.0);
    try std.testing.expectEqual(@as(f64, 1.2345678), measure(cfg, &rng, &.{1.2345678}));
    try std.testing.expectEqual(@as(f64, 0.001), measure(cfg, &rng, &.{0.001})); // no min range, no rounding
}

test "realistic: minimum range, whole centimetres, never outside [min, max]" {
    var rng = Rng.init(7);
    const cfg = ultrasonicProfile(.realistic, 3.0);
    for (0..200) |_| {
        const v = measure(cfg, &rng, &.{1.2345});
        try std.testing.expect(v >= cfg.min_range and v <= cfg.max_range);
        const cm = v / 0.01;
        try std.testing.expectApproxEqAbs(@round(cm), cm, 1e-6); // a whole number of centimetres
    }
    // 5 mm away still reads the 2 cm minimum (can't be closer than the dead zone)
    var calm = cfg;
    calm.noise_abs = 0;
    calm.noise_rel = 0;
    try std.testing.expectApproxEqAbs(@as(f64, 0.02), measure(calm, &rng, &.{0.005}), 1e-12);
}

test "realistic noise is zero-mean with the configured spread" {
    var rng = Rng.init(42);
    var cfg = ultrasonicProfile(.realistic, 3.0);
    cfg.resolution = 0; // measure the raw noise, not the rounding
    const true_d = 1.0;
    const n = 20000;
    var sum: f64 = 0;
    var sum2: f64 = 0;
    for (0..n) |_| {
        const e = measure(cfg, &rng, &.{true_d}) - true_d;
        sum += e;
        sum2 += e * e;
    }
    const mean = sum / n;
    const sd = @sqrt(sum2 / n - mean * mean);
    const want_sd = cfg.noise_abs + cfg.noise_rel * true_d; // 5 mm
    try std.testing.expect(@abs(mean) < 0.0004);
    try std.testing.expectApproxEqAbs(want_sd, sd, 0.0004);
}

test "dropout: missed echoes read max_range at the configured rate" {
    var rng = Rng.init(3);
    var cfg = ultrasonicProfile(.realistic, 3.0);
    cfg.dropout = 0.1;
    var lost: u32 = 0;
    const n = 20000;
    for (0..n) |_| {
        if (measure(cfg, &rng, &.{1.0}) == 3.0) lost += 1;
    }
    const rate = @as(f64, @floatFromInt(lost)) / n;
    try std.testing.expectApproxEqAbs(@as(f64, 0.1), rate, 0.01);
}

test "same seed, same noise (reproducible runs)" {
    const cfg = ultrasonicProfile(.realistic, 3.0);
    var a = Rng.init(99);
    var b = Rng.init(99);
    for (0..50) |_| {
        try std.testing.expectEqual(measure(cfg, &a, &.{1.5}), measure(cfg, &b, &.{1.5}));
    }
}

test "cone angles span -half..+half evenly; one ray is the centre" {
    var buf: [max_rays]f64 = undefined;
    const cfg = ultrasonicProfile(.realistic, 3.0);
    const a = coneAngles(cfg, &buf);
    try std.testing.expectEqual(@as(usize, 5), a.len);
    const half = std.math.degreesToRadians(15.0);
    try std.testing.expectApproxEqAbs(-half, a[0], 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 0), a[2], 1e-12);
    try std.testing.expectApproxEqAbs(half, a[4], 1e-12);
    const one = coneAngles(ultrasonicProfile(.ideal, 3.0), &buf);
    try std.testing.expectEqual(@as(usize, 1), one.len);
    try std.testing.expectEqual(@as(f64, 0), one[0]);
}

test "encoder ticks are integers per revolution" {
    try std.testing.expectEqual(@as(i64, 0), ticksFromAngle(0.001, 360));
    try std.testing.expectEqual(@as(i64, 360), ticksFromAngle(2 * std.math.pi + 1e-9, 360));
    try std.testing.expectEqual(@as(i64, 90), ticksFromAngle(std.math.pi / 2.0 + 1e-9, 360));
    try std.testing.expectEqual(@as(i64, -1), ticksFromAngle(-0.001, 360)); // floor: first tick backwards
}

test "odometry: straight line, in-place spin, and an arc" {
    var o = Odometry{};
    o.update(0.5, 0.5, 0.28); // both wheels 0.5 m
    try std.testing.expectApproxEqAbs(@as(f64, 0.5), o.x, 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 0), o.yaw, 1e-12);

    // spin in place: wheels roll opposite ways; a full turn needs pi*track on each wheel
    var s = Odometry{};
    const arc = std.math.pi * 0.28 / 4.0; // a quarter of the way round, 8 steps
    for (0..8) |_| s.update(-arc / 8.0, arc / 8.0, 0.28);
    try std.testing.expectApproxEqAbs(std.math.pi / 2.0, s.yaw, 1e-9); // 90 degrees CCW
    try std.testing.expectApproxEqAbs(@as(f64, 0), s.x, 1e-9); // did not move

    // quarter circle of radius 1 m, many small steps, ends near (1, 1) facing +y
    var a = Odometry{};
    const steps: usize = 2000;
    const dth = (std.math.pi / 2.0) / @as(f64, @floatFromInt(steps));
    for (0..steps) |_| a.update(dth * (1.0 - 0.14), dth * (1.0 + 0.14), 0.28);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), a.x, 1e-3);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), a.y, 1e-3);
    try std.testing.expectApproxEqAbs(std.math.pi / 2.0, a.yaw, 1e-6);
}
