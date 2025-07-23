const std = @import("std");

pub fn build(b: *std.Build) void {
    // Define build platform option (default to x86_64)
    const build_platform = b.option([]const u8, "platform", "Select build CPU type: x86_64 or aarch64") orelse "x86_64";

    // Set target based on platform
    const query = if (std.mem.eql(u8, build_platform, "aarch64"))
        std.Target.Query.parse(.{ .arch_os_abi = "aarch64-linux-gnu" }) catch unreachable
    else
        std.Target.Query.parse(.{ .arch_os_abi = "x86_64-linux-gnu" }) catch unreachable;
    const target = b.resolveTargetQuery(query);

    // Set build mode (default to ReleaseFast, equivalent to CMake's Release)
    const optimize = b.standardOptimizeOption(.{});

    // Static demo library: Lite_motion_demo_lib
    const demo_lib = b.addStaticLibrary(.{
        .name = "Lite_motion_demo_lib",
        .target = target,
        .optimize = optimize,
    });

    // Add source file for the demo library
    demo_lib.addCSourceFiles(.{
        .files = &.{
            "src/motionexample.cpp",
        },
        .flags = &.{
            "-std=c++11", // Set C++11 standard
            "-w", // Suppress warnings
        },
    });

    // Add include directories for demo library
    demo_lib.addIncludePath(b.path("include"));
    demo_lib.addIncludePath(b.path("include/wrapped"));
    demo_lib.addIncludePath(b.path("lib/eigen3"));

    // Link against standard C++ library
    demo_lib.linkLibC();
    demo_lib.linkLibCpp();

    // Install the demo library
    b.installArtifact(demo_lib);

    // Demo executable: Lite_motion_demo
    const exe = b.addExecutable(.{
        .name = "Lite_motion_demo",
        .target = target,
        .optimize = optimize,
    });

    // Add source file for the executable (compiled as C)
    exe.addCSourceFiles(.{
        .files = &.{
            "main.c",
        },
        .flags = &.{
            "-w", // Suppress warnings
        },
    });

    // Add include directories for the executable
    exe.addIncludePath(b.path("include"));
    exe.addIncludePath(b.path("include/wrapped"));

    // Link against the shared library and demo library
    exe.linkLibrary(demo_lib);
    exe.addLibraryPath(b.path("lib"));
    // Link platform-specific SDK library
    if (std.mem.eql(u8, build_platform, "aarch64")) {
        exe.linkSystemLibrary2("deeprobotics_legged_sdk_aarch64", .{ .needed = true, .preferred_link_mode = .dynamic });
        exe.linkSystemLibrary2("deeprobotics_legged_wrapped_sdk_aarch64", .{ .needed = true, .preferred_link_mode = .dynamic });
    } else {
        exe.linkSystemLibrary2("deeprobotics_legged_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });
        exe.linkSystemLibrary2("deeprobotics_legged_wrapped_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });
    }

    // Link against standard C library (since it links with C libraries)
    exe.linkLibC();

    // Install the executable
    b.installArtifact(exe);

    // Add a run command for the executable
    const run_cmd = b.addRunArtifact(exe);
    run_cmd.step.dependOn(b.getInstallStep());
    if (b.args) |args| {
        run_cmd.addArgs(args);
    }

    // Register the run command as "run"
    // TODO: Setup the LD_LIBRARY_PATH/RPATH during the running stage
    const run_step = b.step("run", "Run the demo executable");
    run_step.dependOn(&run_cmd.step);

    // Translated SDK
    const translate_sdk_headers = b.addTranslateC(.{
        .target = target,
        .optimize = optimize,
        .root_source_file = b.path("include/wrapped.h"),
        .link_libc = true,
    });
    translate_sdk_headers.addIncludePath(b.path("include/wrapped/"));

    const sdk_module = translate_sdk_headers.addModule("Lite3_MotionSDK");
    sdk_module.addLibraryPath(b.path("lib"));
    if (std.mem.eql(u8, build_platform, "aarch64")) {
        sdk_module.linkSystemLibrary("deeprobotics_legged_wrapped_sdk_aarch64", .{ .needed = true, .preferred_link_mode = .dynamic });
        sdk_module.linkSystemLibrary("deeprobotics_legged_sdk_aarch64", .{ .needed = true, .preferred_link_mode = .dynamic });
    } else {
        sdk_module.linkSystemLibrary("deeprobotics_legged_wrapped_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });
        sdk_module.linkSystemLibrary("deeprobotics_legged_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });
    }

    const translate_demo_lib = b.addTranslateC(.{
        .target = target,
        .optimize = optimize,
        .root_source_file = b.path("include/motionexample.h"),
        .link_libc = false,
    });
    translate_demo_lib.addIncludePath(b.path("include/wrapped/"));

    const demo_lib_module = translate_demo_lib.createModule();
    demo_lib_module.linkLibrary(demo_lib);

    const exe_zig = b.addExecutable(.{
        .name = "Lite_motion_demo_zig",
        .root_source_file = b.path("main.zig"),
        .target = target,
        .optimize = optimize,
    });
    exe_zig.root_module.addImport("lite3_motion", sdk_module);
    exe_zig.root_module.addImport("motionexample", demo_lib_module);
    b.installArtifact(exe_zig);
}
