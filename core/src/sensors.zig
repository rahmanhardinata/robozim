//! Sensor lookup. Values are read straight from `mjData.sensordata`.
const mj = @import("mj.zig");
const c = mj.c;

/// Index into `sensordata` of a named sensor, or null.
pub fn sensorAdr(m: *const c.mjModel, name: [:0]const u8) ?usize {
    const id = mj.nameToId(m, c.mjOBJ_SENSOR, name) orelse return null;
    return @intCast(m.sensor_adr[id]);
}

/// Index of a named site (used to draw sensor rays), or null.
pub fn siteId(m: *const c.mjModel, name: [:0]const u8) ?usize {
    return mj.nameToId(m, c.mjOBJ_SITE, name);
}
