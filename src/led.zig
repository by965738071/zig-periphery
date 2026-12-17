const std = @import("std");
const linux = std.os.linux;

pub const LedError = error{ open, io, query, arg, out_of_memory };

pub const Led = struct {
    name: [64]u8 = @splat(0),
    name_len: usize = 0,
    max_brightness: u32 = 0,
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
    c_errno: i32 = 0,

    pub fn init(allocator: std.mem.Allocator) !*Led {
        const self = try allocator.create(Led);
        self.* = .{};
        return self;
    }

    pub fn deinit(self: *Led, allocator: std.mem.Allocator) void {
        allocator.destroy(self);
    }

    pub fn open(self: *Led, name: [:0]const u8) LedError!void {
        if (name.len == 0 or name.len > 63) return self.setError(0, "Opening LED: invalid name", error.arg);

        var path_buf: [256]u8 = undefined;
        const path = std.fmt.bufPrintSentinel(
            &path_buf,
            "/sys/class/leds/{s}/brightness",
            .{name},
            0,
        ) catch return self.setError(0, "Opening LED: path too long", error.arg);

        const opened = openSysfs(path, .{ .ACCMODE = .RDWR });
        if (opened.fd < 0)
            return self.setError(opened.err, "Opening LED: opening 'brightness'", error.open);
        _ = linux.close(opened.fd);

        @memcpy(self.name[0..name.len], name);
        self.name_len = name.len;
        self.name[self.name_len] = 0;

        self.max_brightness = self.getMaxBrightness() catch |err| {
            // Leave the handle closed: max_brightness == 0 would make
            // write() silently turn the LED off instead of reporting an error.
            self.name_len = 0;
            self.max_brightness = 0;
            return err;
        };
    }

    pub fn read(self: *Led) LedError!bool {
        const brightness = try self.getBrightness();
        return brightness != 0;
    }

    pub fn write(self: *Led, value: bool) LedError!void {
        return self.setBrightness(if (value) self.max_brightness else 0);
    }

    pub fn getBrightness(self: *Led) LedError!u32 {
        var path_buf: [256]u8 = undefined;
        const path = try self.attrPath(&path_buf, "brightness");
        var buf: [16]u8 = undefined;
        const n = self.readSysfs(path, &buf) catch |err| return err;
        return std.fmt.parseInt(u32, std.mem.trimEnd(u8, buf[0..n], &.{ '\n', '\r', ' ', 0 }), 10) catch
            return self.setError(0, "Reading LED brightness: unparsable value", error.io);
    }

    pub fn getMaxBrightness(self: *Led) LedError!u32 {
        var path_buf: [256]u8 = undefined;
        const path = try self.attrPath(&path_buf, "max_brightness");
        var buf: [16]u8 = undefined;
        const n = self.readSysfs(path, &buf) catch |err| return err;
        return std.fmt.parseInt(u32, std.mem.trimEnd(u8, buf[0..n], &.{ '\n', '\r', ' ', 0 }), 10) catch
            return self.setError(0, "Reading LED max_brightness: unparsable value", error.query);
    }

    pub fn setBrightness(self: *Led, brightness: u32) LedError!void {
        try self.checkOpen();
        if (brightness > self.max_brightness)
            return self.setError(0, "Setting LED brightness: value above max_brightness", error.arg);

        var path_buf: [256]u8 = undefined;
        const path = try self.attrPath(&path_buf, "brightness");
        var buf: [16]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{brightness}) catch
            return self.setError(0, "Setting LED brightness: value too long", error.arg);
        self.writeSysfs(path, content) catch |err| return err;
    }

    pub fn errmsg(self: *const Led) [:0]const u8 {
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn getErrno(self: *const Led) i32 {
        return self.c_errno;
    }

    // -- Private helpers --

    fn checkOpen(self: *Led) LedError!void {
        if (self.name_len == 0)
            return self.setError(0, "Invalid operation: LED not open", error.arg);
    }

    /// Build `/sys/class/leds/<name>/<attr>` as a NUL-terminated path.
    fn attrPath(self: *Led, path_buf: []u8, attr: []const u8) LedError![:0]u8 {
        if (self.name_len == 0)
            return self.setError(0, "Invalid operation: LED not open", error.arg);
        return std.fmt.bufPrintSentinel(
            path_buf,
            "/sys/class/leds/{s}/{s}",
            .{ self.name[0..self.name_len :0], attr },
            0,
        ) catch return self.setError(0, "LED sysfs path too long", error.arg);
    }

    fn readSysfs(self: *Led, path: [:0]const u8, buf: []u8) LedError!usize {
        const opened = openSysfs(path, .{ .ACCMODE = .RDONLY });
        if (opened.fd < 0)
            return self.setError(opened.err, "Reading LED attribute: open", error.io);
        defer _ = linux.close(opened.fd);

        const n = linux.read(opened.fd, buf.ptr, buf.len);
        if (linux.errno(n) != .SUCCESS)
            return self.setError(errnoOf(n), "Reading LED attribute: read", error.io);
        return n;
    }

    fn writeSysfs(self: *Led, path: [:0]const u8, content: []const u8) LedError!void {
        const opened = openSysfs(path, .{ .ACCMODE = .WRONLY });
        if (opened.fd < 0)
            return self.setError(opened.err, "Writing LED attribute: open", error.io);
        defer _ = linux.close(opened.fd);

        const n = linux.write(opened.fd, content.ptr, content.len);
        if (linux.errno(n) != .SUCCESS)
            return self.setError(errnoOf(n), "Writing LED attribute: write", error.io);
        if (n != content.len)
            return self.setError(@intFromEnum(linux.E.IO), "Writing LED attribute: short write", error.io);
    }

    fn setError(self: *Led, err: i32, comptime msg: []const u8, code: LedError) LedError {
        self.c_errno = err;
        @memset(&self.errmsg_buf, 0);
        if (err != 0) {
            _ = std.fmt.bufPrint(
                &self.errmsg_buf,
                "{s}: {s} [errno {d}]",
                .{ msg, strerror(@intCast(err)), err },
            ) catch {};
        } else {
            _ = std.fmt.bufPrint(&self.errmsg_buf, "{s}", .{msg}) catch {};
        }
        return code;
    }
};

const OpenResult = struct {
    fd: i32,
    err: i32,
};

fn openSysfs(path: [:0]const u8, flags: linux.O) OpenResult {
    const rc = linux.open(path, flags, 0);
    if (linux.errno(rc) != .SUCCESS) return .{ .fd = -1, .err = errnoOf(rc) };
    return .{ .fd = @intCast(rc), .err = 0 };
}

fn errnoOf(rc: anytype) i32 {
    return @intFromEnum(linux.errno(rc));
}

fn strerror(err: u32) []const u8 {
    return switch (err) {
        1 => "Operation not permitted",
        2 => "No such file or directory",
        4 => "Interrupted system call",
        5 => "I/O error",
        6 => "No such device or address",
        9 => "Bad file descriptor",
        11 => "Resource temporarily unavailable",
        13 => "Permission denied",
        14 => "Bad address",
        16 => "Device or resource busy",
        19 => "No such device",
        22 => "Invalid argument",
        // Anything else: the tag name of std.os.linux.E (NOENT, NXIO, ...).
        else => blk: {
            if (err > std.math.maxInt(u16)) break :blk "Unknown error";
            const Tag = @typeInfo(linux.E).@"enum".tag_type;
            break :blk std.enums.tagName(linux.E, @enumFromInt(@as(Tag, @intCast(err)))) orelse "Unknown error";
        },
    };
}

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
    const path = std.fmt.bufPrintSentinel(&path_buf, "/sys/class/leds/{s}/brightness", .{"mmc0"}, 0) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/leds/mmc0/brightness", path);
}

test "LED max_brightness path format" {
    var path_buf: [256]u8 = undefined;
    const path = std.fmt.bufPrintSentinel(&path_buf, "/sys/class/leds/{s}/max_brightness", .{"input3"}, 0) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/leds/input3/max_brightness", path);
}

test "setError records errno and message" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    const result: LedError!void = led.setError(13, "Opening LED", LedError.open);
    try std.testing.expectError(LedError.open, result);
    try std.testing.expectEqual(@as(i32, 13), led.c_errno);
    try std.testing.expect(std.mem.indexOf(u8, led.errmsg(), "Permission denied") != null);
}

test "errmsg buffer is zero-initialized" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    for (led.errmsg_buf) |ch| {
        try std.testing.expectEqual(@as(u8, 0), ch);
    }
}

test "operations on a closed handle fail cleanly" {
    var led = try Led.init(std.heap.page_allocator);
    defer led.deinit(std.heap.page_allocator);
    var buf: [256]u8 = undefined;
    try std.testing.expectError(LedError.arg, led.attrPath(&buf, "brightness"));
    try std.testing.expectError(LedError.arg, led.getBrightness());
    try std.testing.expectError(LedError.arg, led.setBrightness(1));
}

test "errno decoding" {
    try std.testing.expectEqualStrings("Permission denied", strerror(13));
    try std.testing.expectEqualStrings("Invalid argument", strerror(22));
    try std.testing.expectEqualStrings("Unknown error", strerror(99999));
}
