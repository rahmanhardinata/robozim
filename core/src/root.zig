//! simbot core. Knows nothing about JS, Python, serial or the C ABI (rule 1).
pub const mj = @import("mj.zig");
pub const Sim = @import("sim.zig").Sim;
pub const Pose2D = @import("sim.zig").Pose2D;
pub const Mode = @import("sim.zig").Mode;
pub const autopilot = @import("autopilot.zig");
pub const wallfollow = @import("wallfollow.zig");
pub const hardware = @import("hardware.zig");
pub const logic = @import("logic.zig");
pub const AutoKind = @import("sim.zig").AutoKind;
pub const actuators = @import("actuators.zig");
pub const sensors = @import("sensors.zig");

test {
    _ = @import("actuators.zig");
    _ = @import("autopilot.zig");
    _ = @import("wallfollow.zig");
    _ = @import("hardware.zig");
    _ = @import("logic.zig");
}
