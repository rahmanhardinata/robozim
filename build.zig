const std = @import("std");

// ---------------------------------------------------------------------------
// Source lists, taken from MuJoCo 4.0.0's CMakeLists (headers omitted).
// ---------------------------------------------------------------------------

// Runtime engine (src/engine). Built for every target.
const engine_c = [_][]const u8{
    "engine_callback.c",         "engine_collision_box.c",      "engine_collision_continuous.c",
    "engine_collision_convex.c", "engine_collision_driver.c",   "engine_collision_flex.c",
    "engine_collision_gjk.c",    "engine_collision_primitive.c", "engine_collision_sdf.c",
    "engine_core_constraint.c",  "engine_core_smooth.c",        "engine_core_util.c",
    "engine_derivative.c",       "engine_derivative_fd.c",      "engine_forward.c",
    "engine_init.c",             "engine_inverse.c",            "engine_io.c",
    "engine_ipc.c",              "engine_island.c",             "engine_memory.c",
    "engine_metric.c",           "engine_name.c",               "engine_passive.c",
    "engine_print.c",            "engine_ray.c",                "engine_sensor.c",
    "engine_setconst.c",         "engine_sleep.c",              "engine_solver.c",
    "engine_support.c",          "engine_util_blas.c",          "engine_util_errmem.c",
    "engine_util_misc.c",        "engine_util_solve.c",         "engine_util_sparse.c",
    "engine_util_spatial.c",     "engine_vis_init.c",           "engine_vis_interact.c",
    "engine_vis_visualize.c",
};
const engine_cc = [_][]const u8{ "engine_crossplatform.cc", "engine_plugin.cc", "engine_thread.cc" };
// engine_thread.cc is replaced by core/src/wasm_thread.zig on wasm32-wasi (D-004).
const engine_cc_wasi = [_][]const u8{ "engine_crossplatform.cc", "engine_plugin.cc" };
const ccd_c = [_][]const u8{ "ccd.c", "mpr.c", "polytope.c", "support.c", "vec3.c" };

// Model compiler (src/user + src/xml): native-only, used by tools/mjcompile.
const user_cc = [_][]const u8{
    "user_api.cc",        "user_cache.cc",   "user_flexcomp.cc", "user_mesh.cc",
    "user_model.cc",      "user_objects.cc", "user_resolver.cc", "user_resource.cc",
    "user_threadpool.cc", "user_util.cc",    "user_vfs.cc",
};
const user_c = [_][]const u8{"user_init.c"};
const xml_cc = [_][]const u8{
    "xml_api.cc",           "xml_base.cc",           "xml_global.cc", "xml.cc",
    "xml_native_reader.cc", "xml_numeric_format.cc", "xml_native_writer.cc",
    "xml_urdf.cc",          "xml_util.cc",
};
const qhull_c = [_][]const u8{
    "accessors_r.c", "geom2_r.c", "geom_r.c",  "global_r.c",  "io_r.c",         "libqhull_r.c",
    "mem_r.c",       "merge_r.c", "poly2_r.c", "poly_r.c",    "qset_r.c",       "random_r.c",
    "rboxlib_r.c",   "stat_r.c",  "user_r.c",  "usermem_r.c", "userprintf_r.c", "userprintf_rbox_r.c",
};

const c_flags = [_][]const u8{ "-std=c11", "-fno-sanitize=undefined" };
const cc_flags = [_][]const u8{ "-std=c++20", "-fno-sanitize=undefined" };

fn addIncludes(b: *std.Build, mod: *std.Build.Module) void {
    mod.addIncludePath(b.path("third_party/mujoco/include"));
    mod.addIncludePath(b.path("third_party/mujoco/src"));
    mod.addIncludePath(b.path("third_party/libccd/src"));
    mod.addIncludePath(b.path("core/vendor_cfg")); // ccd/config.h
    mod.addCMacro("_GNU_SOURCE", "1");
    mod.addCMacro("CCD_STATIC_DEFINE", "1");
    mod.addCMacro("MJ_STATIC", "1");
}

/// Runtime engine + libccd sources into `mod`.
fn addEngineSources(b: *std.Build, mod: *std.Build.Module, is_wasi: bool) void {
    addIncludes(b, mod);
    if (is_wasi) mod.addCMacro("_POSIX_C_SOURCE", "200809L"); // localtime_r (engine_util_errmem.c)

    const root = b.path("third_party/mujoco/src/engine");
    mod.addCSourceFiles(.{ .root = root, .files = &engine_c, .flags = &c_flags });
    if (is_wasi) {
        // D-004: WASI libc++ has no std::thread / std::mutex.
        const shim = "core/wasm_shim/no_threads_mutex.h"; // relative to build root (compiler cwd)
        const flags = [_][]const u8{ "-std=c++20", "-fno-sanitize=undefined", "-include", shim };
        mod.addCSourceFiles(.{ .root = root, .files = &engine_cc_wasi, .flags = &flags });
    } else {
        mod.addCSourceFiles(.{ .root = root, .files = &engine_cc, .flags = &cc_flags });
    }
    mod.addCSourceFiles(.{ .root = b.path("third_party/libccd/src"), .files = &ccd_c, .flags = &c_flags });
}

/// Model compiler sources + third-party deps into `mod` (native only).
fn addCompilerSources(b: *std.Build, mod: *std.Build.Module) void {
    mod.addIncludePath(b.path("third_party/qhull/src"));
    mod.addIncludePath(b.path("third_party/qhull/src/libqhull_r"));
    mod.addIncludePath(b.path("third_party/lodepng"));
    mod.addIncludePath(b.path("third_party/tinyxml2"));
    mod.addIncludePath(b.path("third_party/tinyobjloader"));
    mod.addIncludePath(b.path("third_party/MarchingCubeCpp"));
    mod.addCMacro("MC_IMPLEM_ENABLE", "1");

    const mj = b.path("third_party/mujoco");
    mod.addCSourceFiles(.{ .root = mj.path(b, "src/user"), .files = &user_cc, .flags = &cc_flags });
    mod.addCSourceFiles(.{ .root = mj.path(b, "src/user"), .files = &user_c, .flags = &c_flags });
    mod.addCSourceFiles(.{ .root = mj.path(b, "src/xml"), .files = &xml_cc, .flags = &cc_flags });
    // Mesh decoders register themselves from static initialisers, so they must
    // be compiled straight into the executable (not a static library).
    const obj_flags = [_][]const u8{ "-std=c++20", "-fno-sanitize=undefined", "-DTINYOBJLOADER_IMPLEMENTATION" };
    mod.addCSourceFiles(.{ .root = mj.path(b, "plugin"), .files = &.{ "stl_decoder/stl_decoder.cc", "gmsh_decoder/gmsh_decoder.cc" }, .flags = &cc_flags });
    mod.addCSourceFiles(.{ .root = mj.path(b, "plugin"), .files = &.{"obj_decoder/obj_decoder.cc"}, .flags = &obj_flags });
    mod.addCSourceFiles(.{ .root = b.path("third_party/qhull/src/libqhull_r"), .files = &qhull_c, .flags = &c_flags });
    mod.addCSourceFiles(.{ .root = b.path("third_party/lodepng"), .files = &.{"lodepng.cpp"}, .flags = &cc_flags });
    mod.addCSourceFiles(.{ .root = b.path("third_party/tinyxml2"), .files = &.{"tinyxml2.cpp"}, .flags = &cc_flags });
}

/// Models compiled to MJB by `zig build mjb`.
const models = [_][]const u8{ "falling_box", "playground", "mobile_robot", "maze", "arm" };

/// Runtime engine static library for `target` (stubs.zig supplies symbols that live in the C++ compiler).
fn addEngine(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.builtin.OptimizeMode) *std.Build.Step.Compile {
    const mod = b.createModule(.{
        .root_source_file = b.path("core/src/stubs.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
        .link_libcpp = true,
    });
    addEngineSources(b, mod, target.result.os.tag == .wasi);
    return b.addLibrary(.{ .name = "mujoco_engine", .root_module = mod, .linkage = .static });
}

/// mujoco.h -> Zig module, via the build system's translate-c step.
fn translateMujoco(b: *std.Build, header: []const u8, target: std.Build.ResolvedTarget, optimize: std.builtin.OptimizeMode) *std.Build.Module {
    const tc = b.addTranslateC(.{
        .root_source_file = b.path(header),
        .target = target,
        .optimize = optimize,
    });
    tc.addIncludePath(b.path("third_party/mujoco/include"));
    tc.defineCMacro("MJ_STATIC", "1");
    return tc.createModule();
}

/// `core` module: knows MuJoCo, knows nothing about JS / Python / the C ABI.
fn addCore(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.builtin.OptimizeMode) *std.Build.Module {
    return b.createModule(.{
        .root_source_file = b.path("core/src/root.zig"),
        .target = target,
        .optimize = optimize,
        .imports = &.{.{ .name = "mujoco_c", .module = translateMujoco(b, "core/src/c.h", target, optimize) }},
    });
}

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const engine = addEngine(b, target, optimize);
    const engine_step = b.step("engine", "Build only the MuJoCo engine static library");
    engine_step.dependOn(&b.addInstallArtifact(engine, .{}).step);

    // --- Link prototype ---
    const proto = b.addExecutable(.{
        .name = "proto",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/proto.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "mujoco_c", .module = translateMujoco(b, "core/src/c.h", target, optimize) }},
        }),
    });
    proto.root_module.linkLibrary(engine);
    const proto_step = b.step("proto", "Build + run the MuJoCo link prototype");
    proto_step.dependOn(&b.addRunArtifact(proto).step);

    // --- mjcompile: XML -> MJB (always native, even when cross-targeting wasm) ---
    const host = b.graph.host;
    const mjc_mod = b.createModule(.{
        .root_source_file = b.path("tools/mjcompile/main.zig"),
        .target = host,
        .optimize = optimize,
        .link_libc = true,
        .link_libcpp = true,
    });
    addEngineSources(b, mjc_mod, false);
    addCompilerSources(b, mjc_mod);
    mjc_mod.addImport("c", translateMujoco(b, "tools/mjcompile/c.h", host, optimize));
    const mjcompile = b.addExecutable(.{ .name = "mjcompile", .root_module = mjc_mod });

    const mjc_step = b.step("mjcompile", "Build the native XML->MJB compiler tool");
    mjc_step.dependOn(&b.addInstallArtifact(mjcompile, .{}).step);

    // --- mjb: models/*.xml -> zig-out/models/*.mjb and web/public/models/*.mjb ---
    const mjb_step = b.step("mjb", "Compile models/*.xml to MJB");
    const web_models = b.addUpdateSourceFiles();
    for (models) |name| {
        const run = b.addRunArtifact(mjcompile);
        run.addFileArg(b.path(b.fmt("models/{s}.xml", .{name})));
        const out = run.addOutputFileArg(b.fmt("{s}.mjb", .{name}));
        mjb_step.dependOn(&b.addInstallFileWithDir(out, .{ .custom = "models" }, b.fmt("{s}.mjb", .{name})).step);
        web_models.addCopyFileToSource(out, b.fmt("web/public/models/{s}.mjb", .{name}));
    }
    mjb_step.dependOn(&web_models.step);

    // --- wasm: api + core + engine for wasm32-wasi -> web/public/simbot.wasm ---
    // Always ReleaseFast: a debug wasm is huge and slow (D-006).
    const wasm_target = b.resolveTargetQuery(.{ .cpu_arch = .wasm32, .os_tag = .wasi });
    const wasm_opt: std.builtin.OptimizeMode = .ReleaseFast;
    const wasm_engine = addEngine(b, wasm_target, wasm_opt);
    const wasm_api = b.createModule(.{
        .root_source_file = b.path("api/api.zig"),
        .target = wasm_target,
        .optimize = wasm_opt,
        .link_libc = true,
        .strip = true, // drops ~4.5 MB of DWARF from the .wasm
        .imports = &.{.{ .name = "core", .module = addCore(b, wasm_target, wasm_opt) }},
    });
    wasm_api.linkLibrary(wasm_engine);
    const wasm = b.addExecutable(.{ .name = "simbot", .root_module = wasm_api });
    wasm.wasi_exec_model = .reactor; // exports only; JS calls _initialize once
    wasm.entry = .disabled;
    wasm.rdynamic = true;

    const wasm_files = b.addUpdateSourceFiles();
    wasm_files.addCopyFileToSource(wasm.getEmittedBin(), "web/public/simbot.wasm");
    const wasm_step = b.step("wasm", "Build web/public/simbot.wasm");
    wasm_step.dependOn(&wasm_files.step);

    const web_step = b.step("web", "Build everything the web viewer needs (wasm + models)");
    web_step.dependOn(wasm_step);
    web_step.dependOn(mjb_step);

    // --- simtest: end-to-end physics check (embeds the compiled MJB) ---
    const st_run = b.addRunArtifact(mjcompile);
    st_run.addFileArg(b.path("models/falling_box.xml"));
    const st_mjb = st_run.addOutputFileArg("falling_box.mjb");
    const simtest = b.addExecutable(.{
        .name = "simtest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/sim_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "mujoco_c", .module = translateMujoco(b, "core/src/c.h", target, optimize) }},
        }),
    });
    simtest.root_module.addAnonymousImport("falling_box.mjb", .{ .root_source_file = st_mjb });
    simtest.root_module.linkLibrary(engine);
    const simtest_step = b.step("simtest", "Build simtest (runs it when the target is native)");
    simtest_step.dependOn(&b.addInstallArtifact(simtest, .{}).step);

    // --- robottest: native behaviour test of models/mobile_robot.xml through `core` ---
    const rt_run = b.addRunArtifact(mjcompile);
    rt_run.addFileArg(b.path("models/mobile_robot.xml"));
    const rt_mjb = rt_run.addOutputFileArg("mobile_robot.mjb");
    const robottest = b.addExecutable(.{
        .name = "robottest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/robot_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "core", .module = addCore(b, target, optimize) }},
        }),
    });
    robottest.root_module.addAnonymousImport("mobile_robot.mjb", .{ .root_source_file = rt_mjb });
    robottest.root_module.linkLibrary(engine);
    const robottest_step = b.step("robottest", "Build robottest (zig-out/bin/robottest)");
    robottest_step.dependOn(&b.addInstallArtifact(robottest, .{}).step);

    // --- unit tests of core ---
    const core_tests = b.addTest(.{ .root_module = addCore(b, target, optimize) });
    core_tests.root_module.linkLibrary(engine);
    const test_step = b.step("test", "Run unit tests");
    test_step.dependOn(&b.addRunArtifact(core_tests).step);

    // --- virtual hardware switches for the autonomy tests: -Drealistic=true -Dodometry=true ---
    const hw_opts = b.addOptions();
    hw_opts.addOption(bool, "realistic", b.option(bool, "realistic", "autotest/mazetest: HC-SR04-like sensors instead of ideal ones") orelse false);
    hw_opts.addOption(bool, "odometry", b.option(bool, "odometry", "autotest/mazetest: navigate by encoder odometry instead of the true pose") orelse false);
    const hw_options = hw_opts.createModule();

    // --- autotest: autopilot driving the real robot in the arena (native) ---
    const at_run = b.addRunArtifact(mjcompile);
    at_run.addFileArg(b.path("models/mobile_robot.xml"));
    const at_mjb = at_run.addOutputFileArg("mobile_robot.mjb");
    const autotest = b.addExecutable(.{
        .name = "autotest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/auto_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{ .{ .name = "core", .module = addCore(b, target, optimize) }, .{ .name = "hw_options", .module = hw_options } },
        }),
    });
    autotest.root_module.addAnonymousImport("mobile_robot.mjb", .{ .root_source_file = at_mjb });
    autotest.root_module.linkLibrary(engine);
    const autotest_step = b.step("autotest", "Build autotest (zig-out/bin/autotest)");
    autotest_step.dependOn(&b.addInstallArtifact(autotest, .{}).step);

    // --- autotrace: debug trace of the autopilot (not part of the product) ---
    const atr_run = b.addRunArtifact(mjcompile);
    atr_run.addFileArg(b.path("models/mobile_robot.xml"));
    const atr_mjb = atr_run.addOutputFileArg("mobile_robot.mjb");
    const autotrace = b.addExecutable(.{
        .name = "autotrace",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/auto_trace.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "core", .module = addCore(b, target, optimize) }},
        }),
    });
    autotrace.root_module.addAnonymousImport("mobile_robot.mjb", .{ .root_source_file = atr_mjb });
    autotrace.root_module.linkLibrary(engine);
    b.step("autotrace", "Build the autopilot debug trace").dependOn(&b.addInstallArtifact(autotrace, .{}).step);

    // --- mazetest: wall follower on the real robot in a maze (native). `-Dmaze=<xml>` picks the maze. ---
    const maze_xml = b.option([]const u8, "maze", "maze MJCF used by mazetest (default models/maze.xml)") orelse "models/maze.xml";
    const mz_run = b.addRunArtifact(mjcompile);
    mz_run.addFileArg(b.path(maze_xml));
    const mz_mjb = mz_run.addOutputFileArg("maze.mjb");
    const mazetest = b.addExecutable(.{
        .name = "mazetest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/maze_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{ .{ .name = "core", .module = addCore(b, target, optimize) }, .{ .name = "hw_options", .module = hw_options } },
        }),
    });
    mazetest.root_module.addAnonymousImport("maze.mjb", .{ .root_source_file = mz_mjb });
    mazetest.root_module.linkLibrary(engine);
    b.step("mazetest", "Build mazetest (zig-out/bin/mazetest)").dependOn(&b.addInstallArtifact(mazetest, .{}).step);

    // --- mazetrace: debug trace of the maze solver (not part of the product) ---
    const mt_run = b.addRunArtifact(mjcompile);
    mt_run.addFileArg(b.path(maze_xml));
    const mt_mjb = mt_run.addOutputFileArg("maze.mjb");
    const mazetrace = b.addExecutable(.{
        .name = "mazetrace",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/maze_trace.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{ .{ .name = "core", .module = addCore(b, target, optimize) }, .{ .name = "hw_options", .module = hw_options } },
        }),
    });
    mazetrace.root_module.addAnonymousImport("maze.mjb", .{ .root_source_file = mt_mjb });
    mazetrace.root_module.linkLibrary(engine);
    b.step("mazetrace", "Build the maze solver debug trace").dependOn(&b.addInstallArtifact(mazetrace, .{}).step);

    // --- hwtest: virtual hardware (odometry drift, motor dead band, sensor cone) on the real robot ---
    const hw_run = b.addRunArtifact(mjcompile);
    hw_run.addFileArg(b.path("models/mobile_robot.xml"));
    const hw_mjb = hw_run.addOutputFileArg("mobile_robot.mjb");
    const hwtest = b.addExecutable(.{
        .name = "hwtest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/hw_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "core", .module = addCore(b, target, optimize) }},
        }),
    });
    hwtest.root_module.addAnonymousImport("mobile_robot.mjb", .{ .root_source_file = hw_mjb });
    hwtest.root_module.linkLibrary(engine);
    b.step("hwtest", "Build hwtest (zig-out/bin/hwtest)").dependOn(&b.addInstallArtifact(hwtest, .{}).step);

    // --- armtest: the 3-DOF arm picks and places a box (native physics check) ---
    const arm_run = b.addRunArtifact(mjcompile);
    arm_run.addFileArg(b.path("models/arm.xml"));
    const arm_mjb = arm_run.addOutputFileArg("arm.mjb");
    const armtest = b.addExecutable(.{
        .name = "armtest",
        .root_module = b.createModule(.{
            .root_source_file = b.path("tools/arm_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{.{ .name = "core", .module = addCore(b, target, optimize) }},
        }),
    });
    armtest.root_module.addAnonymousImport("arm.mjb", .{ .root_source_file = arm_mjb });
    armtest.root_module.linkLibrary(engine);
    b.step("armtest", "Build armtest (zig-out/bin/armtest)").dependOn(&b.addInstallArtifact(armtest, .{}).step);
}

