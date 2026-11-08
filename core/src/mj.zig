//! Thin gateway to the MuJoCo C API (translate-c of mujoco.h).
//! Everything else in core/ goes through this one import.
pub const c = @import("mujoco_c");
