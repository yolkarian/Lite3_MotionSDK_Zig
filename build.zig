const std = @import("std");

const Platform = enum {
    x86_64,
    aarch64,
};

const TargetAndPlatform = struct {
    target: std.Build.ResolvedTarget,
    platform: Platform,
};

const RuntimeLibs = struct {
    sdk: []const u8,
    wrapped_sdk: []const u8,
};

fn parsePlatform(platform_text: []const u8) Platform {
    if (std.mem.eql(u8, platform_text, "x86_64")) return .x86_64;
    if (std.mem.eql(u8, platform_text, "aarch64")) return .aarch64;
    std.debug.panic("unsupported platform '{s}', expected 'x86_64' or 'aarch64'", .{platform_text});
}

fn targetForPlatform(b: *std.Build, platform: Platform) std.Build.ResolvedTarget {
    const arch_os_abi = switch (platform) {
        .x86_64 => "x86_64-linux-gnu",
        .aarch64 => "aarch64-linux-gnu",
    };
    const query = std.Target.Query.parse(.{ .arch_os_abi = arch_os_abi }) catch unreachable;
    return b.resolveTargetQuery(query);
}

fn platformFromTarget(target: std.Build.ResolvedTarget) Platform {
    if (target.result.os.tag != .linux) {
        std.debug.panic("unsupported target OS '{s}', expected linux", .{@tagName(target.result.os.tag)});
    }
    if (!target.result.abi.isGnu()) {
        std.debug.panic("unsupported target ABI '{s}', expected gnu", .{@tagName(target.result.abi)});
    }

    return switch (target.result.cpu.arch) {
        .x86_64 => .x86_64,
        .aarch64 => .aarch64,
        else => |arch| std.debug.panic("unsupported target architecture '{s}', expected x86_64 or aarch64", .{@tagName(arch)}),
    };
}

fn resolveTargetAndPlatform(b: *std.Build) TargetAndPlatform {
    const standard_target = b.standardTargetOptions(.{});
    const platform_option = b.option([]const u8, "platform", "Legacy platform shortcut: x86_64 or aarch64");

    if (platform_option) |platform_text| {
        const platform = parsePlatform(platform_text);
        return .{
            .target = targetForPlatform(b, platform),
            .platform = platform,
        };
    }

    return .{
        .target = standard_target,
        .platform = platformFromTarget(standard_target),
    };
}

fn runtimeLibsForPlatform(platform: Platform) RuntimeLibs {
    return switch (platform) {
        .aarch64 => .{
            .sdk = "libdeeprobotics_legged_sdk_aarch64.so",
            .wrapped_sdk = "libdeeprobotics_legged_wrapped_sdk_aarch64.so",
        },
        .x86_64 => .{
            .sdk = "libdeeprobotics_legged_sdk_x86_64.so",
            .wrapped_sdk = "libdeeprobotics_legged_wrapped_sdk_x86_64.so",
        },
    };
}

fn exposeRuntimeLibs(b: *std.Build, platform: Platform) std.Build.LazyPath {
    const libs = runtimeLibsForPlatform(platform);
    const runtime_libs = b.addNamedWriteFiles("runtime_libs");
    _ = runtime_libs.addCopyFile(b.path(b.fmt("lib/{s}", .{libs.sdk})), libs.sdk);
    _ = runtime_libs.addCopyFile(b.path(b.fmt("lib/{s}", .{libs.wrapped_sdk})), libs.wrapped_sdk);

    const runtime_libs_dir = runtime_libs.getDirectory();
    b.addNamedLazyPath("runtime_libs", runtime_libs_dir);

    return runtime_libs_dir;
}

fn installRuntimeLibs(b: *std.Build, runtime_libs_dir: std.Build.LazyPath) void {
    b.installDirectory(.{
        .source_dir = runtime_libs_dir,
        .install_dir = .lib,
        .install_subdir = "",
    });
}

fn linkPlatformSdk(module: *std.Build.Module, platform: Platform) void {
    const b = module.owner;
    const libs = runtimeLibsForPlatform(platform);

    module.addObjectFile(b.path(b.fmt("lib/{s}", .{libs.wrapped_sdk})));
    module.addObjectFile(b.path(b.fmt("lib/{s}", .{libs.sdk})));
    module.addRPathSpecial("$ORIGIN/../lib");
}

pub fn build(b: *std.Build) void {
    const target_and_platform = resolveTargetAndPlatform(b);
    const target = target_and_platform.target;
    const platform = target_and_platform.platform;

    const optimize = b.standardOptimizeOption(.{});
    const runtime_libs_dir = exposeRuntimeLibs(b, platform);
    installRuntimeLibs(b, runtime_libs_dir);

    // Static demo library: Lite_motion_demo_lib
    const demo_lib_module = b.createModule(.{
        .target = target,
        .optimize = optimize,
        .link_libc = true,
        .link_libcpp = true,
    });
    demo_lib_module.addCSourceFiles(.{
        .files = &.{"src/motionexample.cpp"},
        .flags = &.{
            "-std=c++11", // Set C++11 standard
            "-w", // Suppress warnings
        },
    });
    demo_lib_module.addIncludePath(b.path("include"));
    demo_lib_module.addIncludePath(b.path("include/wrapped"));
    demo_lib_module.addIncludePath(b.path("lib/eigen3"));

    const demo_lib = b.addLibrary(.{
        .name = "Lite_motion_demo_lib",
        .root_module = demo_lib_module,
        .linkage = .static,
    });
    b.installArtifact(demo_lib);

    // Demo executable: Lite_motion_demo
    const exe_module = b.createModule(.{
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    exe_module.addCSourceFiles(.{
        .files = &.{"main.c"},
        .flags = &.{"-w"}, // Suppress warnings
    });
    exe_module.addIncludePath(b.path("include"));
    exe_module.addIncludePath(b.path("include/wrapped"));
    exe_module.linkLibrary(demo_lib);
    linkPlatformSdk(exe_module, platform);

    const exe = b.addExecutable(.{
        .name = "Lite_motion_demo",
        .root_module = exe_module,
    });
    b.installArtifact(exe);

    // Add a run command for the executable
    const run_cmd = b.addRunArtifact(exe);
    run_cmd.step.dependOn(b.getInstallStep());
    if (b.args) |args| {
        run_cmd.addArgs(args);
    }

    // Register the run command as "run"
    const run_step = b.step("run", "Run the demo executable");
    run_step.dependOn(&run_cmd.step);

    // Public raw SDK modules. Both names point at the wrapped SDK C API.
    const translate_sdk_headers = b.addTranslateC(.{
        .target = target,
        .optimize = optimize,
        .root_source_file = b.path("include/wrapped.h"),
        .link_libc = true,
    });
    translate_sdk_headers.addIncludePath(b.path("include/wrapped"));

    const sdk_module = translate_sdk_headers.addModule("motion_sdk");
    linkPlatformSdk(sdk_module, platform);

    const legacy_sdk_module = translate_sdk_headers.addModule("Lite3_MotionSDK");
    linkPlatformSdk(legacy_sdk_module, platform);

    // Public demo helper module. This is kept for compatibility with the old
    // two-import Zig example; new Zig code should prefer lite3_motion_sdk.
    const translate_demo_headers = b.addTranslateC(.{
        .target = target,
        .optimize = optimize,
        .root_source_file = b.path("include/motionexample.h"),
        .link_libc = true,
    });
    translate_demo_headers.addIncludePath(b.path("include/wrapped"));

    const motionexample_module = translate_demo_headers.addModule("motionexample");
    motionexample_module.linkLibrary(demo_lib);

    // Public combined module for Zig-only development. It translates the SDK
    // wrapper and demo helper headers together, so RobotCmd/RobotData types are
    // shared and no cross-module pointer casts are required by users.
    const translate_combined_headers = b.addTranslateC(.{
        .target = target,
        .optimize = optimize,
        .root_source_file = b.path("include/lite3_motion_sdk.h"),
        .link_libc = true,
    });
    translate_combined_headers.addIncludePath(b.path("include"));
    translate_combined_headers.addIncludePath(b.path("include/wrapped"));

    const lite3_module = translate_combined_headers.addModule("lite3_motion_sdk");
    linkPlatformSdk(lite3_module, platform);
    lite3_module.linkLibrary(demo_lib);

    const exe_zig_module = b.createModule(.{
        .root_source_file = b.path("main.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = true,
    });
    exe_zig_module.addImport("lite3_motion_sdk", lite3_module);

    const exe_zig = b.addExecutable(.{
        .name = "Lite_motion_demo_zig",
        .root_module = exe_zig_module,
    });
    b.installArtifact(exe_zig);
}
