//! Thin gateway to the MuJoCo C API (translate-c of mujoco.h).
//! Everything else in core/ goes through this one import.
pub const c = @import("mujoco_c");

/// Look up a named object (`c.mjOBJ_BODY`, `c.mjOBJ_SENSOR`, ...). Null if absent.
pub fn nameToId(m: *const c.mjModel, kind: c_uint, name: [:0]const u8) ?usize {
    const id = c.mj_name2id(m, @intCast(kind), name.ptr);
    return if (id < 0) null else @intCast(id);
}

/// Value of a `<custom><numeric name=... data="x"/></custom>` entry (first element).
pub fn numeric(m: *const c.mjModel, name: [:0]const u8) ?f64 {
    const id = nameToId(m, c.mjOBJ_NUMERIC, name) orelse return null;
    if (m.numeric_size[id] < 1) return null;
    return m.numeric_data[@intCast(m.numeric_adr[id])];
}

/// All values of a `<custom><numeric name=... data="a b c"/></custom>` entry. Borrowed from the model.
pub fn numericSlice(m: *const c.mjModel, name: [:0]const u8) ?[]const f64 {
    const id = nameToId(m, c.mjOBJ_NUMERIC, name) orelse return null;
    const n: usize = @intCast(m.numeric_size[id]);
    const adr: usize = @intCast(m.numeric_adr[id]);
    return m.numeric_data[adr..][0..n];
}
