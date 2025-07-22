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

    // Shared library: Lite_motion
    const lib = b.addSharedLibrary(.{
        .name = "Lite_motion",
        .target = target,
        .optimize = optimize,
    });

    // Add source files for the shared library
    lib.addCSourceFiles(.{
        .files = &.{
            "src/wrapped/udpsocket.cpp",
            "src/wrapped/udpserver.cpp",
            "src/wrapped/dr_timer.cpp",
            "src/wrapped/receiver.cpp",
            "src/wrapped/sender.cpp",
            "src/wrapped/command.cpp",
        },
        .flags = &.{
            "-std=c++11", // Set C++11 standard
            "-w", // Suppress warnings
        },
    });

    // Add include directories
    lib.addIncludePath(b.path("include/wrapped"));
    lib.addIncludePath(b.path("include/common"));
    lib.addIncludePath(b.path("include"));
    lib.addIncludePath(b.path("lib/eigen3"));

    // Add library search path
    lib.addLibraryPath(b.path("lib"));

    // Link against standard C++ library
    lib.linkLibC();
    lib.linkSystemLibrary("stdc++");
    lib.linkSystemLibrary2("deeprobotics_legged_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });

    // Link platform-specific SDK library
    // if (std.mem.eql(u8, build_platform, "aarch64")) {
    //     lib.linkSystemLibrary2("deeprobotics_legged_sdk_aarch64", .{ .needed = true, .preferred_link_mode = .dynamic });
    // } else {
    //     lib.linkSystemLibrary2("deeprobotics_legged_sdk_x86_64", .{ .needed = true, .preferred_link_mode = .dynamic });
    // }

    // Install the shared library
    b.installArtifact(lib);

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
    demo_lib.linkSystemLibrary("stdc++");
    demo_lib.linkLibC();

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
    exe.linkLibrary(lib);
    exe.linkLibrary(demo_lib);

    // Link against standard C++ library (since it links with C++ libraries)
    exe.linkLibC();
    exe.linkLibCpp();

    // Install the executable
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
}
