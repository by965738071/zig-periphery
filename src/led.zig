const std = @import("std");
const linux = std.os.linux;

pub const LedError = error{ open, io, query, arg, out_of_memory };

pub const Led = struct {
    name: [64]u8,
    name_len: usize,
    max_brightness: u32,
    errmsg_buf: [96]u8 = @splat(0), //.{0},
    c_errno: i32 = 0,

    pub fn init(allocator: std.mem.Allocator) !*Led {
        const self = try allocator.create(Led);
        self.* = .{ .name = @splat(0), .name_len = 0, .max_brightness = 0 };
        return self;
    }

    pub fn deinit(self: *Led, allocator: std.mem.Allocator) void {
        allocator.destroy(self);
    }

    pub fn open(self: *Led, name: [:0]const u8) LedError!void {
        var path_buf: [256]u8 = undefined;
        const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/brightness", .{name}) catch return LedError.arg;

        const fd = linux.open(path.ptr, .{ .ACCMODE = .RDWR }, 0);
        if (fd < 0) return self.setError(@intCast(-fd), "Opening LED: opening 'brightness'");
        linux.close(fd);

        @memcpy(self.name[0..@min(name.len, 63)], name[0..@min(name.len, 63)]);
        self.name_len = @min(name.len, 63);
        self.name[self.name_len] = 0;

        self.max_brightness = self.getMaxBrightness() catch return LedError.query;
    }

    pub fn read(self: *Led) LedError!bool {
        const brightness = self.getBrightness() catch return LedError.io;
        return brightness != 0;
    }

    pub fn write(self: *Led, value: bool) LedError!void {
        return self.setBrightness(if (value) self.max_brightness else 0);
    }

    pub fn getBrightness(self: *Led) LedError!u32 {
        var path_buf: [256]u8 = undefined;
        const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/brightness", .{self.name[0..self.name_len :0]}) catch return LedError.io;
        var buf: [16]u8 = undefined;
        const n = self.readSysfs(path, &buf) catch return LedError.io;
        return std.fmt.parseInt(u32, std.mem.trimRight(u8, buf[0..n], &.{ '\n', 0 }), 10) catch return LedError.io;
    }

    pub fn getMaxBrightness(self: *Led) LedError!u32 {
        var path_buf: [256]u8 = undefined;
        const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/max_brightness", .{self.name[0..self.name_len :0]}) catch return LedError.query;
        var buf: [16]u8 = undefined;
        const n = self.readSysfs(path, &buf) catch return LedError.query;
        return std.fmt.parseInt(u32, std.mem.trimRight(u8, buf[0..n], &.{ '\n', 0 }), 10) catch return LedError.query;
    }

    pub fn setBrightness(self: *Led, brightness: u32) LedError!void {
        if (brightness > self.max_brightness) return LedError.arg;
        var path_buf: [256]u8 = undefined;
        const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/brightness", .{self.name[0..self.name_len :0]}) catch return LedError.io;
        var buf: [16]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{brightness}) catch return LedError.io;
        self.writeSysfs(path, content) catch return LedError.io;
    }

    pub fn errmsg(self: *Led) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    fn setError(self: *Led, err: i32, msg: []const u8) LedError {
        self.c_errno = err;
        @memcpy(self.errmsg_buf[0..@min(msg.len, 95)], msg[0..@min(msg.len, 95)]);
        return if (msg[0] == 'O') LedError.open else if (msg[0] == 'I') LedError.io else LedError.query;
    }

    fn readSysfs(self: *Led, path: []const u8, buf: []u8) !usize {
        _ = self;
        const fd = linux.open(path.ptr, .{ .ACCMODE = .RDONLY }, 0);
        if (fd < 0) return error.IoError;
        defer linux.close(fd);
        const n = linux.read(fd, buf.ptr, buf.len);
        if (n < 0) return error.IoError;
        return @intCast(n);
    }

    fn writeSysfs(self: *Led, path: []const u8, content: []const u8) !void {
        _ = self;
        const fd = linux.open(path.ptr, .{ .ACCMODE = .WRONLY }, 0);
        if (fd < 0) return error.IoError;
        defer linux.close(fd);
        const n = linux.write(fd, content.ptr, content.len);
        if (n < 0) return error.IoError;
    }
};

// ============================================================================
// Tests
// ============================================================================

test "Led.init() creates default state" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    try std.testing.expectEqual(@as(usize, 0), led.name_len);
    try std.testing.expectEqual(@as(u32, 0), led.max_brightness);
    try std.testing.expectEqual(@as(i32, 0), led.c_errno);
}

test "LedError enum covers expected cases" {
    // Verify all error variants exist
    const e1: LedError = LedError.open;
    const e2: LedError = LedError.io;
    try std.testing.expect(e1 != e2);
}

test "LED sysfs path format" {
    var path_buf: [256]u8 = undefined;
    const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/brightness", .{"mmc0"}) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/leds/mmc0/brightness", path);
}

test "LED max_brightness path format" {
    var path_buf: [256]u8 = undefined;
    const path = std.fmt.bufPrint(&path_buf, "/sys/class/leds/{s}/max_brightness", .{"input3"}) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/leds/input3/max_brightness", path);
}

test "setError sets errmsg buffer" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    const result: LedError!void = led.setError(2, "Opening LED");
    try std.testing.expectError(LedError.open, result);
    try std.testing.expectEqual(@as(i32, 2), led.c_errno);
}

test "errmsg buffer is zero-initialized" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    for (led.errmsg_buf) |ch| {
        try std.testing.expectEqual(@as(u8, 0), ch);
    }
}
