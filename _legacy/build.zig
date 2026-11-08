const std = @import("std");

pub fn build(b: *std.Build) void {
    const optimize = b.standardOptimizeOption(.{});

    const wasm = b.addExecutable(.{
        .name = "physics",
        .root_module = b.createModule(.{
            .root_source_file = b.path("engine/src/main.zig"),
            .target = b.resolveTargetQuery(.{
                .cpu_arch = .wasm32,
                .os_tag = .freestanding,
            }),
            .optimize = optimize,
        }),
    });
    wasm.rdynamic = true;
    wasm.entry = .disabled;

    b.installArtifact(wasm);

    // ------------------------------------------------ Unit Tests
    const target = b.standardTargetOptions(.{});
    const kin_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("engine/src/kinematics.zig"),
            .target = target,
            .optimize = optimize,
        }),
    });
    const sensor_tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("engine/src/sensors.zig"),
            .target = target,
            .optimize = optimize,
        }),
    });

    const test_step = b.step("test", "Jalankan semua unit test fisika robozim");
    test_step.dependOn(&b.addRunArtifact(kin_tests).step);
    test_step.dependOn(&b.addRunArtifact(sensor_tests).step);
}
