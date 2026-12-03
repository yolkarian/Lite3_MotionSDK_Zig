const std = @import("std");

const sdk_libs = struct {
    const x86_64 = "libdeeprobotics_legged_sdk_x86_64.so";
    const aarch64 = "libdeeprobotics_legged_sdk_aarch64.so";
};

fn sdkLibraryName(target: std.Build.ResolvedTarget) []const u8 {
    return switch (target.result.cpu.arch) {
        .x86_64 => sdk_libs.x86_64,
        .aarch64 => sdk_libs.aarch64,
        else => @panic("Lite3 Motion SDK only supports x86_64 and aarch64 Linux targets"),
    };
}

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    if (target.result.os.tag == .linux) {
        if (!target.result.abi.isGnu()) {
            @panic("the official DeepRobotics library requires the gnu ABI");
        }
        addVendorArtifacts(b, target, optimize);
    } else {
        std.log.warn(
            "skipping Lite_motion_demo: {s} is not a Linux target (tests still work)",
            .{@tagName(target.result.os.tag)},
        );
    }

    // The vendor bindings are Linux-only, but the data types and motion
    // helpers are portable, so the unit tests always run on the build host.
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

fn addVendorArtifacts(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.builtin.OptimizeMode,
) void {
    const lib_name = sdkLibraryName(target);
    const lib_path = b.fmt("lib/{s}", .{lib_name});

    // The official library is linked into the module, together with the
    // $ORIGIN/../lib runpath, so consumers only add the module import.
    const sdk_module = b.addModule("lite3_motion_sdk", .{
        .root_source_file = b.path("src/lite3_motion_sdk.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    sdk_module.addObjectFile(b.path(lib_path));
    sdk_module.addRPathSpecial("$ORIGIN/../lib");

    b.installFile(lib_path, b.fmt("lib/{s}", .{lib_name}));

    const exe = b.addExecutable(.{
        .name = "Lite_motion_demo",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
            .link_libc = true,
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

    // Robot-free test of the vendor bindings; run it on any Linux host.
    const loopback = b.addExecutable(.{
        .name = "lite3_loopback_test",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/loopback_test.zig"),
            .target = target,
            .optimize = optimize,
            .link_libc = true,
            .imports = &.{
                .{ .name = "lite3_motion_sdk", .module = sdk_module },
            },
        }),
    });
    const install_loopback = b.addInstallArtifact(loopback, .{});
    const loopback_step = b.step("loopback", "Build the Linux loopback SDK test");
    loopback_step.dependOn(&install_loopback.step);
}
