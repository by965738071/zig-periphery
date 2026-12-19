const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    // ================================================================
    // Zig 绑定模块（纯 Zig 实现，无 C 依赖）
    // ================================================================
    const bindings = [_]struct { name: []const u8, install: bool = true }{
        .{ .name = "gpio" },
        .{ .name = "i2c" },
        .{ .name = "spi" },
        .{ .name = "serial" },
        .{ .name = "led" },
        .{ .name = "pwm" },
        .{ .name = "mmio" },
        .{ .name = "version" },
        // Shared errno/strerror/ioctl helpers. Internal: it is compiled and
        // tested here (otherwise its tests would never run, since importing a
        // file does not pull in its tests) but not installed for users.
        .{ .name = "error", .install = false },
    };

    const test_step = b.step("test", "Run all module tests");
    const check_step = b.step("check", "Compile all modules without installing");

    for (bindings) |bnd| {
        const mod = b.addModule(bnd.name, .{
            .root_source_file = b.path(b.fmt("src/{s}.zig", .{bnd.name})),
            .target = target,
            .optimize = optimize,
        });

        // Compiling each module as a static library makes the default
        // `zig build` actually type-check every module (it used to be a
        // no-op), and gives downstream users a .a to link against.
        const lib = b.addLibrary(.{
            .name = bnd.name,
            .root_module = mod,
            .linkage = .static,
        });
        check_step.dependOn(&lib.step);
        if (bnd.install) b.installArtifact(lib);

        // `addTest` only builds the test binary; `addRunArtifact` is what
        // actually executes it. Without the run step `zig build test`
        // reported success no matter how many tests failed.
        const t = b.addTest(.{ .root_module = mod, .name = b.fmt("{s}_test", .{bnd.name}) });
        const run = b.addRunArtifact(t);
        test_step.dependOn(&run.step);
    }
}
