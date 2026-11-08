//! Stubs for MuJoCo symbols that live in the C++ model compiler (src/user,
//! src/xml), which the runtime engine deliberately does not build.
//! See docs/DECISIONS.md D-002.

/// Needed by `mj_saveModel` (engine_io.c). Saving a model needs file I/O and
/// the VFS from src/user; the runtime never saves, so report failure.
export fn mju_writeResource(
    name: [*:0]const u8,
    buffer: ?*const anyopaque,
    nbytes: i64,
    vfs: ?*const anyopaque,
    err: ?[*]u8,
    nerror: usize,
) i64 {
    _ = .{ name, buffer, nbytes, vfs };
    if (err) |e| if (nerror > 0) {
        const msg = "mju_writeResource is not available in the simbot runtime";
        const n = @min(msg.len, nerror - 1);
        @memcpy(e[0..n], msg[0..n]);
        e[n] = 0;
    };
    return -1;
}

comptime {
    // wasm32-wasi has no std::thread: replace engine_thread.cc (see build.zig).
    if (@import("builtin").os.tag == .wasi) _ = @import("wasm_thread.zig");
}
