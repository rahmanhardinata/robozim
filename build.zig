const std = @import("std");

// MuJoCo runtime engine sources (src/engine/CMakeLists.txt, minus headers).
// The compiler (src/user, src/xml) is deliberately NOT built here: it is C++
// heavy and only needed by the native `mjcompile` tool (XML -> MJB).
const engine_c = [_][]const u8{
    "engine_callback.c",         "engine_collision_box.c",   "engine_collision_continuous.c",
    "engine_collision_convex.c", "engine_collision_driver.c", "engine_collision_flex.c",
    "engine_collision_gjk.c",    "engine_collision_primitive.c", "engine_collision_sdf.c",
    "engine_core_constraint.c",  "engine_core_smooth.c",     "engine_core_util.c",
    "engine_derivative.c",       "engine_derivative_fd.c",   "engine_forward.c",
    "engine_init.c",             "engine_inverse.c",         "engine_io.c",
    "engine_ipc.c",              "engine_island.c",          "engine_memory.c",
    "engine_metric.c",           "engine_name.c",            "engine_passive.c",
    "engine_print.c",            "engine_ray.c",             "engine_sensor.c",
    "engine_setconst.c",         "engine_sleep.c",           "engine_solver.c",
    "engine_support.c",          "engine_util_blas.c",       "engine_util_errmem.c",
    "engine_util_misc.c",        "engine_util_solve.c",      "engine_util_sparse.c",
    "engine_util_spatial.c",     "engine_vis_init.c",        "engine_vis_interact.c",
    "engine_vis_visualize.c",
};
const engine_cc = [_][]const u8{
    "engine_crossplatform.cc", "engine_plugin.cc", "engine_thread.cc",
};
// engine_thread.cc is replaced by core/src/wasm_thread.zig on wasm32-wasi.
const engine_cc_wasi = [_][]const u8{ "engine_crossplatform.cc", "engine_plugin.cc" };
const ccd_c = [_][]const u8{ "ccd.c", "mpr.c", "polytope.c", "support.c", "vec3.c" };

const c_flags = [_][]const u8{ "-std=c11", "-fno-sanitize=undefined" };
const cc_flags = [_][]const u8{ "-std=c++20", "-fno-sanitize=undefined" };

/// Static library with the MuJoCo runtime engine + libccd for `target`.
fn addMujocoEngine(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.builtin.OptimizeMode) *std.Build.Step.Compile {
    const mod = b.createModule(.{
        .root_source_file = b.path("core/src/stubs.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
        .link_libcpp = true,
    });
    mod.addIncludePath(b.path("third_party/mujoco/include"));
    mod.addIncludePath(b.path("third_party/mujoco/src"));
    mod.addIncludePath(b.path("third_party/libccd/src"));
    mod.addIncludePath(b.path("core/vendor_cfg")); // ccd/config.h
    mod.addCMacro("_GNU_SOURCE", "1");
    mod.addCMacro("CCD_STATIC_DEFINE", "1");
    mod.addCMacro("MJ_STATIC", "1");

    const is_wasi = target.result.os.tag == .wasi;
    if (is_wasi) mod.addCMacro("_POSIX_C_SOURCE", "200809L"); // enables localtime_r (engine_util_errmem.c)

    mod.addCSourceFiles(.{ .root = b.path("third_party/mujoco/src/engine"), .files = &engine_c, .flags = &c_flags });
    if (is_wasi) {
        // D-004: no std::thread / std::mutex in WASI libc++.
        const shim = "core/wasm_shim/no_threads_mutex.h"; // relative to the build root (compiler cwd)
        const wasi_cc_flags = [_][]const u8{ "-std=c++20", "-fno-sanitize=undefined", "-include", shim };
        mod.addCSourceFiles(.{ .root = b.path("third_party/mujoco/src/engine"), .files = &engine_cc_wasi, .flags = &wasi_cc_flags });
    } else {
        mod.addCSourceFiles(.{ .root = b.path("third_party/mujoco/src/engine"), .files = &engine_cc, .flags = &cc_flags });
    }
    mod.addCSourceFiles(.{ .root = b.path("third_party/libccd/src"), .files = &ccd_c, .flags = &c_flags });

    return b.addLibrary(.{ .name = "mujoco_engine", .root_module = mod, .linkage = .static });
}

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const engine = addMujocoEngine(b, target, optimize);

    // mujoco.h -> Zig module, via the build system's translate-c step.
    const tc = b.addTranslateC(.{
        .root_source_file = b.path("core/src/c.h"),
        .target = target,
        .optimize = optimize,
    });
    tc.addIncludePath(b.path("third_party/mujoco/include"));
    tc.defineCMacro("MJ_STATIC", "1");

    const engine_step = b.step("engine", "Build only the MuJoCo engine static library");
    engine_step.dependOn(&b.addInstallArtifact(engine, .{}).step);

    const proto = b.addExecutable(.{
        .name = "proto",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/proto.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "mujoco_c", .module = tc.createModule() }},
        }),
    });
    proto.root_module.linkLibrary(engine);

    const proto_step = b.step("proto", "Build + run the MuJoCo link prototype");
    const run = b.addRunArtifact(proto);
    proto_step.dependOn(&run.step);
}
