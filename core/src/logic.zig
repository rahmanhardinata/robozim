//! The first visual graph: front range -> distance comparison -> one action per branch.
const std = @import("std");

pub const Action = enum(i32) {
    forward = 0,
    left = 1,
    right = 2,
    stop = 3,

    pub const Command = struct { v: f64 = 0, omega: f64 = 0 };

    pub fn command(self: Action) Command {
        return switch (self) {
            .forward => .{ .v = 0.35 },
            .left => .{ .omega = 1.4 },
            .right => .{ .omega = -1.4 },
            .stop => .{},
        };
    }
};

pub const Branch = enum(i32) { near = 0, clear = 1 };

pub const Decision = struct {
    distance: f64,
    branch: Branch,
    action: Action,
};

pub const Graph = struct {
    threshold: f64,
    near: Action,
    clear: Action,

    pub fn init(threshold: f64, near: Action, clear: Action) ?Graph {
        if (!std.math.isFinite(threshold) or threshold < 0.10 or threshold > 2.0) return null;
        return .{ .threshold = threshold, .near = near, .clear = clear };
    }

    pub fn evaluate(self: Graph, distance: f64) Decision {
        const near = distance < self.threshold;
        return .{
            .distance = distance,
            .branch = if (near) .near else .clear,
            .action = if (near) self.near else self.clear,
        };
    }
};

test "changing the threshold changes the active branch and its configured action" {
    const short = Graph.init(0.30, .left, .forward).?;
    const long = Graph.init(0.50, .right, .stop).?;
    try std.testing.expectEqual(Decision{ .distance = 0.30, .branch = .clear, .action = .forward }, short.evaluate(0.30));
    const decision = long.evaluate(0.30);
    try std.testing.expectEqual(Decision{ .distance = 0.30, .branch = .near, .action = .right }, decision);
    try std.testing.expectEqual(Action.Command{ .omega = -1.4 }, decision.action.command());
    try std.testing.expectEqual(Action.Command{}, long.evaluate(6.0).action.command());
}

test "thresholds outside the editor range are rejected" {
    try std.testing.expect(Graph.init(0.10, .left, .forward) != null);
    try std.testing.expect(Graph.init(2.0, .left, .forward) != null);
    for ([_]f64{ 0.09, 2.01, std.math.nan(f64), std.math.inf(f64) }) |invalid| {
        try std.testing.expect(Graph.init(invalid, .left, .forward) == null);
    }
}
