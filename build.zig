const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const sdk_module = b.addModule("lite3_motion_sdk", .{
        .root_source_file = b.path("src/lite3_motion_sdk.zig"),
        .target = target,
        .optimize = optimize,
    });

    if (target.result.os.tag == .linux) {
        addDemo(b, target, optimize, sdk_module);
        addCApi(b, target, optimize);
    } else {
        std.log.warn(
            "skipping Lite_motion_demo: {s} is not a Linux target (tests still work)",
            .{@tagName(target.result.os.tag)},
        );
    }

    // The transport is Linux-only, but protocol and motion helpers are not,
    // so the unit tests always run on the build host.
    const tests = b.addTest(.{
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/tests.zig"),
            .target = b.graph.host,
            .optimize = optimize,
        }),
    });

    const test_step = b.step("test", "Run SDK unit tests");
    test_step.dependOn(&b.addRunArtifact(tests).step);
}

fn addCApi(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.builtin.OptimizeMode,
) void {
    const c_api_module = b.createModule(.{
        .root_source_file = b.path("src/c_api.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    const c_lib = b.addLibrary(.{
        .name = "lite3_motion_sdk",
        .root_module = c_api_module,
        .linkage = .static,
    });
    const install_c_lib = b.addInstallArtifact(c_lib, .{});
    const install_headers = b.addInstallDirectory(.{
        .source_dir = b.path("include"),
        .install_dir = .header,
        .install_subdir = "",
    });
    b.getInstallStep().dependOn(&install_c_lib.step);
    b.getInstallStep().dependOn(&install_headers.step);

    const c_test = b.addExecutable(.{
        .name = "lite3_c_api_test",
        .root_module = b.createModule(.{
            .target = target,
            .optimize = optimize,
            .link_libc = true,
        }),
    });
    c_test.root_module.addCSourceFiles(.{
        .files = &.{"tests/c_api_test.c"},
        .flags = &.{ "-std=c11", "-Wall", "-D_DEFAULT_SOURCE" },
    });
    c_test.root_module.addIncludePath(b.path("include"));
    c_test.root_module.addIncludePath(b.path("include/wrapped"));
    c_test.root_module.linkLibrary(c_lib);
    c_test.root_module.linkSystemLibrary("pthread", .{});

    const install_c_test = b.addInstallArtifact(c_test, .{});
    const c_test_step = b.step("c-test", "Build the C API library, headers and test");
    c_test_step.dependOn(&install_c_lib.step);
    c_test_step.dependOn(&install_headers.step);
    c_test_step.dependOn(&install_c_test.step);

    const run_c_test = b.addRunArtifact(c_test);
    const c_run_step = b.step("c-test-run", "Run the C API test on this Linux host");
    c_run_step.dependOn(&run_c_test.step);
}

fn addDemo(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.builtin.OptimizeMode,
    sdk_module: *std.Build.Module,
) void {
    const exe = b.addExecutable(.{
        .name = "Lite_motion_demo",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{
                .{ .name = "lite3_motion_sdk", .module = sdk_module },
            },
        }),
    });
    b.installArtifact(exe);

    const run_cmd = b.addRunArtifact(exe);
    run_cmd.step.dependOn(b.getInstallStep());
    run_cmd.addPassthruArgs();

    const run_step = b.step("run", "Run the stand-up demo");
    run_step.dependOn(&run_cmd.step);

    // Robot-free transport test; run it on any Linux host.
    const loopback = b.addExecutable(.{
        .name = "lite3_loopback_test",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/loopback_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{
                .{ .name = "lite3_motion_sdk", .module = sdk_module },
            },
        }),
    });
    const install_loopback = b.addInstallArtifact(loopback, .{});
    const loopback_step = b.step("loopback", "Build the Linux loopback transport test");
    loopback_step.dependOn(&install_loopback.step);

    // Progressive hardware validation tool (stage0..stage6).
    const hw_test = b.addExecutable(.{
        .name = "lite3_hw_test",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/hw_test.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{
                .{ .name = "lite3_motion_sdk", .module = sdk_module },
            },
        }),
    });
    const install_hw_test = b.addInstallArtifact(hw_test, .{});
    const hw_test_step = b.step("hw-test", "Build the staged hardware test tool");
    hw_test_step.dependOn(&install_hw_test.step);
}
