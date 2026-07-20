const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    // ================================================================
    // Zig 绑定模块（纯 Zig 实现，无 C 依赖）
    // ================================================================
    const bindings = [_]struct { name: []const u8 }{
        .{ .name = "gpio" },
        .{ .name = "i2c" },
        .{ .name = "spi" },
        .{ .name = "serial" },
        .{ .name = "led" },
        .{ .name = "pwm" },
        .{ .name = "mmio" },
        .{ .name = "version" },
    };

    const test_step = b.step("test", "Run all module tests");

    for (bindings) |bnd| {
        const mod = b.addModule(bnd.name, .{
            .root_source_file = b.path(b.fmt("src/{s}.zig", .{bnd.name})),
            .target = target,
            .optimize = optimize,
        });
        const t = b.addTest(.{ .root_module = mod, .name = b.fmt("{s}_test", .{bnd.name}) });
        test_step.dependOn(&t.step);
    }
}
