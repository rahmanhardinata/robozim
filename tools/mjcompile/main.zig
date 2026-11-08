//! mjcompile: native tool, MuJoCo XML -> MJB (binary model).
//! usage: mjcompile <input.xml> <output.mjb>
//! The MJB is tied to the exact MuJoCo version that wrote it (see D-001).
const std = @import("std");
const c = @import("c");

pub export fn main(argc: c_int, argv: [*]const [*:0]const u8) c_int {
    if (argc != 3) {
        std.debug.print("usage: mjcompile <input.xml> <output.mjb>\n", .{});
        return 2;
    }
    var err: [1024:0]u8 = undefined;
    err[0] = 0;
    const m = c.mj_loadXML(argv[1], null, &err, err.len) orelse {
        std.debug.print("mjcompile: {s}: {s}\n", .{ argv[1], @as([*:0]const u8, &err) });
        return 1;
    };
    defer c.mj_deleteModel(m);

    const size: usize = @intCast(c.mj_sizeModel(m));
    const buf = c.malloc(size) orelse return 1;
    defer c.free(buf);
    c.mj_saveModel(m, null, buf, @intCast(size));

    const f = c.fopen(argv[2], "wb") orelse {
        std.debug.print("mjcompile: cannot open {s} for writing\n", .{argv[2]});
        return 1;
    };
    defer _ = c.fclose(f);
    if (c.fwrite(buf, 1, size, f) != size) return 1;
    // Silent on success: the Zig build runner reports any stderr output of a run
    // step as a "failed command", even with exit code 0.
    return 0;
}
