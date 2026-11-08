//! simbot core. Knows nothing about JS, Python, serial or the C ABI (rule 1).
pub const mj = @import("mj.zig");
pub const Sim = @import("sim.zig").Sim;
pub const Pose2D = @import("sim.zig").Pose2D;
pub const actuators = @import("actuators.zig");
pub const sensors = @import("sensors.zig");

test {
    _ = @import("actuators.zig");
}
