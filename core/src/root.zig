//! simbot core. Knows nothing about JS, Python, serial or the C ABI (rule 1).
pub const mj = @import("mj.zig");
pub const Sim = @import("sim.zig").Sim;

test {
    _ = @import("sim.zig");
}
