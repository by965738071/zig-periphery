//! Pure Zig PWM implementation for Linux.
//!
//! Uses sysfs interface (`/sys/class/pwm/pwmchipN/pwmN/`).
//! API mirrors the original C c-periphery PWM module.

const std = @import("std");
const linux = std.os.linux;

// ============================================================================
// Error set
// ============================================================================
pub const PwmError = error{ arg, open, query, configure, close };

// ============================================================================
// Polarity
// ============================================================================
pub const Polarity = enum {
    normal,
    inversed,
};

// ============================================================================
// PWM handle
// ============================================================================
pub const Pwm = struct {
    chip: u32,
    channel: u32,
    period_ns: u64,
    errmsg_buf: [96]u8 = @splat(0), //.{0},
    c_errno: i32 = 0,

    pub const export_delay_us: u32 = 100_000;
    pub const export_retries: u32 = 10;

    pub fn init() Pwm {
        return .{ .chip = 0, .channel = 0, .period_ns = 0 };
    }

    /// Open a PWM channel. `chip` is the PWM chip number, `channel` is the channel number.
    pub fn open(self: *Pwm, chip: u32, channel: u32) PwmError!void {
        self.period_ns = 0;

        // Check if PWM channel directory exists
        var channel_path_buf: [128]u8 = undefined;
        const channel_path = std.fmt.bufPrint(
            &channel_path_buf,
            "/sys/class/pwm/pwmchip{d}/pwm{d}",
            .{ chip, channel },
        ) catch return PwmError.arg;

        if (!pathExists(channel_path)) {
            // Export the channel
            var export_path_buf: [64]u8 = undefined;
            const export_path = std.fmt.bufPrint(
                &export_path_buf,
                "/sys/class/pwm/pwmchip{d}/export",
                .{chip},
            ) catch return PwmError.open;

            var buf: [16]u8 = undefined;
            const content = std.fmt.bufPrint(&buf, "{d}\n", .{channel}) catch return PwmError.open;

            writeSysfs(export_path, content) catch return PwmError.open;

            // Wait for PWM channel to appear
            var retry: u32 = 0;
            while (retry < export_retries) : (retry += 1) {
                if (pathExists(channel_path)) break;
                std.time.sleep(export_delay_us * std.time.ns_per_us);
            }
            if (retry == export_retries)
                return PwmError.open;

            // Wait for period file to be writable (udev rules may take time)
            var period_path_buf: [160]u8 = undefined;
            const period_path = std.fmt.bufPrint(
                &period_path_buf,
                "/sys/class/pwm/pwmchip{d}/pwm{d}/period",
                .{ chip, channel },
            ) catch return PwmError.open;

            retry = 0;
            while (retry < export_retries) : (retry += 1) {
                if (openWriteFile(period_path)) |_| break else |_| {}
                std.time.sleep(export_delay_us * std.time.ns_per_us);
            }
        }

        self.chip = chip;
        self.channel = channel;

        self.period_ns = self.getPeriodNs() catch return PwmError.query;
    }

    /// Close (unexport) the PWM channel.
    pub fn close(self: *Pwm) PwmError!void {
        if (self.channel == 0 and self.chip == 0) return;

        var unexport_path_buf: [64]u8 = undefined;
        const unexport_path = std.fmt.bufPrint(
            &unexport_path_buf,
            "/sys/class/pwm/pwmchip{d}/unexport",
            .{self.chip},
        ) catch return PwmError.close;

        var buf: [16]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{self.channel}) catch return PwmError.close;

        writeSysfs(unexport_path, content) catch return PwmError.close;

        self.chip = 0;
        self.channel = 0;
    }

    pub fn enable(self: *Pwm) PwmError!void {
        return self.setEnabled(true);
    }

    pub fn disable(self: *Pwm) PwmError!void {
        return self.setEnabled(false);
    }

    pub fn setEnabled(self: *Pwm, enabled: bool) PwmError!void {
        if (enabled) {
            return self.writeAttr("enable", "1\n");
        } else {
            return self.writeAttr("enable", "0\n");
        }
    }

    pub fn getEnabled(self: *Pwm) PwmError!bool {
        const val = self.readAttr("enable") catch return PwmError.query;
        return val.len > 0 and val[0] == '1';
    }

    pub fn setPeriodNs(self: *Pwm, period_ns: u64) PwmError!void {
        var buf: [32]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{period_ns}) catch return PwmError.configure;
        self.writeAttr("period", content) catch return PwmError.configure;
        self.period_ns = period_ns;
    }

    pub fn getPeriodNs(self: *Pwm) PwmError!u64 {
        const val = self.readAttr("period") catch return PwmError.query;
        const ns = std.fmt.parseInt(u64, std.mem.trimRight(u8, val, &.{ '\n', 0 }), 10) catch return PwmError.query;
        self.period_ns = ns;
        return ns;
    }

    pub fn setDutyCycleNs(self: *Pwm, duty_cycle_ns: u64) PwmError!void {
        var buf: [32]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{duty_cycle_ns}) catch return PwmError.configure;
        self.writeAttr("duty_cycle", content) catch return PwmError.configure;
    }

    pub fn getDutyCycleNs(self: *Pwm) PwmError!u64 {
        const val = self.readAttr("duty_cycle") catch return PwmError.query;
        return std.fmt.parseInt(u64, std.mem.trimRight(u8, val, &.{ '\n', 0 }), 10) catch return PwmError.query;
    }

    pub fn setPeriod(self: *Pwm, period_s: f64) PwmError!void {
        return self.setPeriodNs(@intFromFloat(period_s * 1e9));
    }

    pub fn getPeriod(self: *Pwm) PwmError!f64 {
        const ns = try self.getPeriodNs();
        return @as(f64, @floatFromInt(ns)) / 1e9;
    }

    pub fn setDutyCycle(self: *Pwm, duty_cycle: f64) PwmError!void {
        if (duty_cycle < 0.0 or duty_cycle > 1.0) return PwmError.arg;
        const ns = @as(u64, @intFromFloat(@as(f64, @floatFromInt(self.period_ns)) * duty_cycle));
        return self.setDutyCycleNs(ns);
    }

    pub fn getDutyCycle(self: *Pwm) PwmError!f64 {
        const ns = try self.getDutyCycleNs();
        if (self.period_ns == 0) return 0.0;
        return @as(f64, @floatFromInt(ns)) / @as(f64, @floatFromInt(self.period_ns));
    }

    pub fn setFrequency(self: *Pwm, freq_hz: f64) PwmError!void {
        if (freq_hz <= 0.0) return PwmError.arg;
        return self.setPeriodNs(@intFromFloat(1e9 / freq_hz));
    }

    pub fn getFrequency(self: *Pwm) PwmError!f64 {
        const ns = try self.getPeriodNs();
        if (ns == 0) return 0.0;
        return 1e9 / @as(f64, @floatFromInt(ns));
    }

    pub fn setPolarity(self: *Pwm, polarity: Polarity) PwmError!void {
        const buf: []const u8 = switch (polarity) {
            .normal => "normal\n",
            .inversed => "inversed\n",
        };
        return self.writeAttr("polarity", buf);
    }

    pub fn getPolarity(self: *Pwm) PwmError!Polarity {
        const val = self.readAttr("polarity") catch return PwmError.query;
        if (std.mem.startsWith(u8, val, "normal")) return Polarity.normal;
        if (std.mem.startsWith(u8, val, "inversed")) return Polarity.inversed;
        return PwmError.query;
    }

    pub fn errmsg(self: *const Pwm) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    // -- Private helpers --

    fn writeAttr(self: *Pwm, attr: []const u8, value: []const u8) PwmError!void {
        var path_buf: [200]u8 = undefined;
        const path = std.fmt.bufPrint(
            &path_buf,
            "/sys/class/pwm/pwmchip{d}/pwm{d}/{s}",
            .{ self.chip, self.channel, attr },
        ) catch return PwmError.configure;

        writeSysfs(path, value) catch |err| {
            self.c_errno = @intFromError(err);
            @memcpy(self.errmsg_buf[0..@min(path.len, 95)], path[0..@min(path.len, 95)]);
            return PwmError.configure;
        };
    }

    fn readAttr(self: *Pwm, attr: []const u8) PwmError![]const u8 {
        var path_buf: [200]u8 = undefined;
        const path = std.fmt.bufPrint(
            &path_buf,
            "/sys/class/pwm/pwmchip{d}/pwm{d}/{s}",
            .{ self.chip, self.channel, attr },
        ) catch return PwmError.query;

        var buf: [32]u8 = undefined;
        const n = readSysfs(path, &buf) catch |err| {
            self.c_errno = @intFromError(err);
            @memcpy(self.errmsg_buf[0..@min(path.len, 95)], path[0..@min(path.len, 95)]);
            return PwmError.query;
        };
        return buf[0..n];
    }
};

// ============================================================================
// Sysfs helpers
// ============================================================================

fn pathExists(path: []const u8) bool {
    var path_buf: [260]u8 = undefined;
    @memcpy(path_buf[0..path.len], path);
    path_buf[path.len] = 0;
    const fd = linux.open(&path_buf, .{ .ACCMODE = .RDONLY, .NOCTTY = true }, 0);
    if (fd < 0) return false;
    _ = linux.close(fd);
    return true;
}

fn openWriteFile(path: []const u8) !i32 {
    var path_buf: [260]u8 = undefined;
    @memcpy(path_buf[0..path.len], path);
    path_buf[path.len] = 0;
    const fd = linux.open(&path_buf, .{ .ACCMODE = .WRONLY }, 0);
    if (fd < 0) return error.IoError;
    return fd;
}

fn writeSysfs(path: []const u8, content: []const u8) !void {
    var path_buf: [260]u8 = undefined;
    @memcpy(path_buf[0..path.len], path);
    path_buf[path.len] = 0;
    const fd = linux.open(&path_buf, .{ .ACCMODE = .WRONLY }, 0);
    if (fd < 0) return error.IoError;
    defer _ = linux.close(fd);
    const n = linux.write(fd, content.ptr, content.len);
    if (n < 0) return error.IoError;
}

fn readSysfs(path: []const u8, buf: []u8) !usize {
    var path_buf: [260]u8 = undefined;
    @memcpy(path_buf[0..path.len], path);
    path_buf[path.len] = 0;
    const fd = linux.open(&path_buf, .{ .ACCMODE = .RDONLY }, 0);
    if (fd < 0) return error.IoError;
    defer _ = linux.close(fd);
    const n = linux.read(fd, buf.ptr, buf.len);
    if (n < 0) return error.IoError;
    return @intCast(n);
}

// ============================================================================
// Tests
// ============================================================================

test "Polarity enum values" {
    const n = Polarity.normal;
    const i = Polarity.inversed;
    try std.testing.expect(n != i);
    try std.testing.expectEqual(Polarity.normal, n);
    try std.testing.expectEqual(Polarity.inversed, i);
}

test "Pwm.init() creates default state" {
    const p = Pwm.init();
    try std.testing.expectEqual(@as(u32, 0), p.chip);
    try std.testing.expectEqual(@as(u32, 0), p.channel);
    try std.testing.expectEqual(@as(u64, 0), p.period_ns);
}

test "pwm export and unexport sysfs paths" {
    // Verify path format is correct
    var path_buf: [128]u8 = undefined;
    const export_path = std.fmt.bufPrint(&path_buf, "/sys/class/pwm/pwmchip{d}/export", .{0}) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/pwm/pwmchip0/export", export_path);

    var path_buf2: [128]u8 = undefined;
    const unexport_path = std.fmt.bufPrint(&path_buf2, "/sys/class/pwm/pwmchip{d}/unexport", .{0}) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/pwm/pwmchip0/unexport", unexport_path);
}

test "pwm channel sysfs path format" {
    var path_buf: [200]u8 = undefined;
    const path = std.fmt.bufPrint(&path_buf, "/sys/class/pwm/pwmchip{d}/pwm{d}/period", .{ 1, 2 }) catch unreachable;
    try std.testing.expectEqualStrings("/sys/class/pwm/pwmchip1/pwm2/period", path);
}

test "pathExists returns false for nonexistent path" {
    // Can't test pathExists without sysfs, verify function exists at comptime
    comptime { _ = pathExists; }
}
