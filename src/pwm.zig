//! Pure Zig PWM implementation for Linux.
//!
//! Uses sysfs interface (`/sys/class/pwm/pwmchipN/pwmN/`).
//! API mirrors the original C c-periphery PWM module.

const std = @import("std");
const linux = std.os.linux;
const sys = @import("error.zig");

const errnoOf = sys.errnoOf;
const strerror = sys.strerror;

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
    chip: u32 = 0,
    channel: u32 = 0,
    period_ns: u64 = 0,
    // Distinguishes "chip 0 channel 0" from "not open": a plain
    // `chip == 0 and channel == 0` test would make close() a no-op for the
    // most common configuration.
    is_open: bool = false,
    // True only when this handle exported the channel itself. Closing a
    // channel somebody else exported must not unexport it out from under
    // its owner.
    exported_by_us: bool = false,
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
    c_errno: i32 = 0,

    pub const export_delay_us: u32 = 100_000;
    pub const export_retries: u32 = 10;

    pub fn init() Pwm {
        return .{};
    }

    /// Open a PWM channel. `chip` is the PWM chip number, `channel` is the channel number.
    pub fn open(self: *Pwm, chip: u32, channel: u32) PwmError!void {
        self.close() catch {};
        self.* = .{ .errmsg_buf = @splat(0) };
        self.chip = chip;
        self.channel = channel;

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

            const export_errno = writeSysfs(export_path, content);
            if (export_errno != 0) {
                self.c_errno = export_errno;
                return self.setError("Exporting PWM channel", error.open);
            }
            self.exported_by_us = true;

            // Wait for PWM channel to appear
            var retry: u32 = 0;
            while (retry < export_retries) : (retry += 1) {
                if (pathExists(channel_path)) break;
                sleepNs(export_delay_us * std.time.ns_per_us);
            }
            if (retry == export_retries) {
                self.setMsg("PWM channel did not appear after export");
                return PwmError.open;
            }

            // Wait for period file to be writable (udev rules may take time)
            var period_path_buf: [160]u8 = undefined;
            const period_path = std.fmt.bufPrint(
                &period_path_buf,
                "/sys/class/pwm/pwmchip{d}/pwm{d}/period",
                .{ chip, channel },
            ) catch return PwmError.open;

            retry = 0;
            while (retry < export_retries) : (retry += 1) {
                if (openWritable(period_path)) break;
                sleepNs(export_delay_us * std.time.ns_per_us);
            }
            if (retry == export_retries) {
                // The channel exists but its attributes never became usable;
                // undo the export we just performed instead of leaving it
                // claimed, and report the failure.
                self.close() catch {};
                self.setMsg("PWM channel period file did not become writable");
                return PwmError.open;
            }
        }

        self.is_open = true;
        self.period_ns = self.getPeriodNs() catch |err| {
            // Best-effort undo of the export so a failed open does not leave
            // the channel claimed in sysfs.
            self.close() catch {};
            return err;
        };
    }

    /// Close the PWM channel. Unexports it only if this handle exported it.
    pub fn close(self: *Pwm) PwmError!void {
        if (!self.is_open) return;

        if (!self.exported_by_us) {
            // Pre-existing channel (or an open() that never got as far as
            // exporting): drop the handle without touching sysfs.
            self.resetState();
            return;
        }

        var unexport_path_buf: [64]u8 = undefined;
        const unexport_path = std.fmt.bufPrint(
            &unexport_path_buf,
            "/sys/class/pwm/pwmchip{d}/unexport",
            .{self.chip},
        ) catch return PwmError.close;

        var buf: [16]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{self.channel}) catch return PwmError.close;

        const unexport_errno = writeSysfs(unexport_path, content);
        if (unexport_errno != 0) {
            self.c_errno = unexport_errno;
            return self.setError("Unexporting PWM channel", error.close);
        }

        self.resetState();
    }

    fn resetState(self: *Pwm) void {
        self.is_open = false;
        self.exported_by_us = false;
        self.chip = 0;
        self.channel = 0;
        self.period_ns = 0;
        self.c_errno = 0;
    }

    pub fn enable(self: *Pwm) PwmError!void {
        return self.setEnabled(true);
    }

    pub fn disable(self: *Pwm) PwmError!void {
        return self.setEnabled(false);
    }

    pub fn setEnabled(self: *Pwm, enabled: bool) PwmError!void {
        try self.checkOpen();
        return self.writeAttr("enable", if (enabled) "1\n" else "0\n");
    }

    pub fn getEnabled(self: *Pwm) PwmError!bool {
        try self.checkOpen();
        var buf: [32]u8 = undefined;
        const val = try self.readAttr("enable", &buf);
        return val.len > 0 and val[0] == '1';
    }

    pub fn setPeriodNs(self: *Pwm, period_ns: u64) PwmError!void {
        try self.checkOpen();
        if (period_ns == 0) return PwmError.arg;
        var buf: [32]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{period_ns}) catch return PwmError.configure;
        try self.writeAttr("period", content);
        self.period_ns = period_ns;
    }

    pub fn getPeriodNs(self: *Pwm) PwmError!u64 {
        try self.checkOpen();
        var buf: [32]u8 = undefined;
        const val = try self.readAttr("period", &buf);
        const ns = std.fmt.parseInt(u64, trimNumeric(val), 10) catch
            return self.setError("Reading PWM period: unparsable value", error.query);
        self.period_ns = ns;
        return ns;
    }

    pub fn setDutyCycleNs(self: *Pwm, duty_cycle_ns: u64) PwmError!void {
        try self.checkOpen();
        var buf: [32]u8 = undefined;
        const content = std.fmt.bufPrint(&buf, "{d}\n", .{duty_cycle_ns}) catch return PwmError.configure;
        try self.writeAttr("duty_cycle", content);
    }

    pub fn getDutyCycleNs(self: *Pwm) PwmError!u64 {
        try self.checkOpen();
        var buf: [32]u8 = undefined;
        const val = try self.readAttr("duty_cycle", &buf);
        return std.fmt.parseInt(u64, trimNumeric(val), 10) catch
            return self.setError("Reading PWM duty_cycle: unparsable value", error.query);
    }

    pub fn setPeriod(self: *Pwm, period_s: f64) PwmError!void {
        if (!(period_s > 0.0) or !std.math.isFinite(period_s)) return PwmError.arg;
        return self.setPeriodNs(try checkedU64FromFloat(period_s * 1e9));
    }

    pub fn getPeriod(self: *Pwm) PwmError!f64 {
        const ns = try self.getPeriodNs();
        return @as(f64, @floatFromInt(ns)) / 1e9;
    }

    pub fn setDutyCycle(self: *Pwm, duty_cycle: f64) PwmError!void {
        if (duty_cycle < 0.0 or duty_cycle > 1.0 or !std.math.isFinite(duty_cycle))
            return PwmError.arg;
        // The ratio is relative to the period; make sure we know it.
        if (self.period_ns == 0) self.period_ns = try self.getPeriodNs();
        const ns = try checkedU64FromFloat(@as(f64, @floatFromInt(self.period_ns)) * duty_cycle);
        return self.setDutyCycleNs(ns);
    }

    pub fn getDutyCycle(self: *Pwm) PwmError!f64 {
        const ns = try self.getDutyCycleNs();
        if (self.period_ns == 0) return 0.0;
        return @as(f64, @floatFromInt(ns)) / @as(f64, @floatFromInt(self.period_ns));
    }

    pub fn setFrequency(self: *Pwm, freq_hz: f64) PwmError!void {
        if (!(freq_hz > 0.0) or !std.math.isFinite(freq_hz)) return PwmError.arg;
        return self.setPeriodNs(try checkedU64FromFloat(1e9 / freq_hz));
    }

    pub fn getFrequency(self: *Pwm) PwmError!f64 {
        const ns = try self.getPeriodNs();
        if (ns == 0) return 0.0;
        return 1e9 / @as(f64, @floatFromInt(ns));
    }

    pub fn setPolarity(self: *Pwm, polarity: Polarity) PwmError!void {
        try self.checkOpen();
        const buf: []const u8 = switch (polarity) {
            .normal => "normal\n",
            .inversed => "inversed\n",
        };
        return self.writeAttr("polarity", buf);
    }

    pub fn getPolarity(self: *Pwm) PwmError!Polarity {
        try self.checkOpen();
        var buf: [32]u8 = undefined;
        const val = try self.readAttr("polarity", &buf);
        if (std.mem.startsWith(u8, val, "normal")) return Polarity.normal;
        if (std.mem.startsWith(u8, val, "inversed")) return Polarity.inversed;
        return self.setError("Reading PWM polarity: unknown value", error.query);
    }

    pub fn errmsg(self: *const Pwm) [:0]const u8 {
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn getErrno(self: *const Pwm) i32 {
        return self.c_errno;
    }

    // -- Private helpers --

    fn checkOpen(self: *Pwm) PwmError!void {
        self.c_errno = 0;
        if (!self.is_open)
            return self.setError("Invalid operation: PWM channel not open", error.open);
    }

    fn writeAttr(self: *Pwm, attr: []const u8, value: []const u8) PwmError!void {
        var path_buf: [200]u8 = undefined;
        const path = std.fmt.bufPrint(
            &path_buf,
            "/sys/class/pwm/pwmchip{d}/pwm{d}/{s}",
            .{ self.chip, self.channel, attr },
        ) catch return PwmError.configure;

        const err = writeSysfs(path, value);
        if (err != 0) {
            self.c_errno = err;
            return self.setError("Writing PWM attribute", error.configure);
        }
        self.c_errno = 0;
    }

    /// `out` is supplied by the caller: returning a slice of a local buffer
    /// here would hand out a dangling pointer.
    fn readAttr(self: *Pwm, attr: []const u8, out: []u8) PwmError![]const u8 {
        var path_buf: [200]u8 = undefined;
        const path = std.fmt.bufPrint(
            &path_buf,
            "/sys/class/pwm/pwmchip{d}/pwm{d}/{s}",
            .{ self.chip, self.channel, attr },
        ) catch return PwmError.query;

        const opened = openSysfs(path, .{ .ACCMODE = .RDONLY });
        if (opened.fd < 0) {
            self.c_errno = opened.err;
            return self.setError("Reading PWM attribute", error.query);
        }
        defer _ = linux.close(opened.fd);

        const n = linux.read(opened.fd, out.ptr, out.len);
        if (linux.errno(n) != .SUCCESS) {
            self.c_errno = errnoOf(n);
            return self.setError("Reading PWM attribute", error.query);
        }
        self.c_errno = 0;
        return out[0..n];
    }

    fn setError(self: *Pwm, comptime msg: []const u8, err: PwmError) PwmError {
        @memset(&self.errmsg_buf, 0);
        if (self.c_errno != 0) {
            _ = std.fmt.bufPrint(
                &self.errmsg_buf,
                "{s}: {s} [errno {d}]",
                .{ msg, strerror(@intCast(self.c_errno)), self.c_errno },
            ) catch {};
        } else {
            _ = std.fmt.bufPrint(&self.errmsg_buf, "{s}", .{msg}) catch {};
        }
        return err;
    }

    fn setMsg(self: *Pwm, comptime msg: []const u8) void {
        self.c_errno = 0;
        @memset(&self.errmsg_buf, 0);
        _ = std.fmt.bufPrint(&self.errmsg_buf, "{s}", .{msg}) catch {};
    }
};

// ============================================================================
// Sysfs helpers
// ============================================================================

const OpenResult = struct {
    fd: i32,
    err: i32,
};

/// Open a sysfs path, returning the fd (or -1 with `err` set to errno).
fn openSysfs(path: []const u8, flags: linux.O) OpenResult {
    var path_buf: [260]u8 = undefined;
    if (path.len >= path_buf.len) return .{ .fd = -1, .err = @backingInt(linux.E.INVAL) };
    @memcpy(path_buf[0..path.len], path);
    path_buf[path.len] = 0;
    // `path_buf[0..path.len :0]` carries the NUL we just wrote.
    const rc = linux.open(path_buf[0..path.len :0], flags, 0);
    if (linux.errno(rc) != .SUCCESS) return .{ .fd = -1, .err = errnoOf(rc) };
    return .{ .fd = @intCast(rc), .err = 0 };
}

fn pathExists(path: []const u8) bool {
    const opened = openSysfs(path, .{ .ACCMODE = .RDONLY, .NOCTTY = true });
    if (opened.fd < 0) return false;
    _ = linux.close(opened.fd);
    return true;
}

/// Returns true when `path` could be opened for writing.
fn openWritable(path: []const u8) bool {
    const opened = openSysfs(path, .{ .ACCMODE = .WRONLY });
    if (opened.fd < 0) return false;
    _ = linux.close(opened.fd);
    return true;
}

/// Write `content` to a sysfs attribute. Returns 0 on success, otherwise the
/// errno that made it fail (0-length writes count as EIO).
fn writeSysfs(path: []const u8, content: []const u8) i32 {
    const opened = openSysfs(path, .{ .ACCMODE = .WRONLY });
    if (opened.fd < 0) return opened.err;
    defer _ = linux.close(opened.fd);

    const n = linux.write(opened.fd, content.ptr, content.len);
    if (linux.errno(n) != .SUCCESS) return errnoOf(n);
    if (n != content.len) return @backingInt(linux.E.IO);
    return 0;
}

/// Convert a non-negative float to u64 without trapping on overflow/NaN.
fn checkedU64FromFloat(value: f64) PwmError!u64 {
    const max_as_float: f64 = @floatFromInt(std.math.maxInt(u64));
    // maxInt(u64) rounds up to 2^64 in f64, which is already out of range.
    if (!std.math.isFinite(value) or value < 0.0 or value >= max_as_float)
        return PwmError.arg;
    return @intFromFloat(value);
}

/// Strip the trailing newline/space/NUL that sysfs appends to numeric values.
fn trimNumeric(val: []const u8) []const u8 {
    return std.mem.trimEnd(u8, val, &.{ '\n', '\r', ' ', 0 });
}

/// Sleep for `ns` nanoseconds, restarting on EINTR.
fn sleepNs(ns: u64) void {
    var req: linux.timespec = .{
        .sec = @intCast(ns / std.time.ns_per_s),
        .nsec = @intCast(ns % std.time.ns_per_s),
    };
    while (true) {
        var rem: linux.timespec = undefined;
        const rc = linux.nanosleep(&req, &rem);
        switch (linux.errno(rc)) {
            .SUCCESS => return,
            .INTR => req = rem,
            else => return,
        }
    }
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
    try std.testing.expectEqual(false, p.is_open);
    try std.testing.expectEqual(@as(i32, 0), p.c_errno);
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

test "trimNumeric strips sysfs trailing bytes" {
    try std.testing.expectEqualStrings("1000000", trimNumeric("1000000\n"));
    try std.testing.expectEqualStrings("1000000", trimNumeric("1000000\r\n"));
    try std.testing.expectEqualStrings("0", trimNumeric("0"));
    try std.testing.expectEqualStrings("", trimNumeric(""));
}

test "closed handle rejects attribute access" {
    var p = Pwm.init();
    try std.testing.expectError(PwmError.open, p.setEnabled(true));
    try std.testing.expectError(PwmError.open, p.getEnabled());
    try std.testing.expectError(PwmError.open, p.getPeriodNs());
    try std.testing.expectError(PwmError.open, p.setPeriod(0.001));
    try std.testing.expectError(PwmError.open, p.setPolarity(.normal));
}

test "chip 0 channel 0 is a real channel, not a closed handle" {
    var p = Pwm.init();
    p.chip = 0;
    p.channel = 0;
    p.is_open = true;
    // This handle exported the channel, so close() must attempt the unexport
    // (which fails on a host without sysfs) rather than silently returning.
    p.exported_by_us = true;
    try std.testing.expectError(PwmError.close, p.close());
}

test "close does not unexport a channel it did not export" {
    var p = Pwm.init();
    p.chip = 0;
    p.channel = 0;
    p.is_open = true;
    p.period_ns = 1_000_000;
    // Not ours: no sysfs write, no error even without /sys/class/pwm.
    try p.close();
    try std.testing.expectEqual(false, p.is_open);
    try std.testing.expectEqual(false, p.exported_by_us);
    try std.testing.expectEqual(@as(u64, 0), p.period_ns);
    try std.testing.expectEqual(@as(i32, 0), p.c_errno);
}

test "argument validation" {
    var p = Pwm.init();
    p.is_open = true;
    try std.testing.expectError(PwmError.arg, p.setPeriod(-1.0));
    try std.testing.expectError(PwmError.arg, p.setFrequency(0.0));
    try std.testing.expectError(PwmError.arg, p.setDutyCycle(1.5));
    try std.testing.expectError(PwmError.arg, p.setPeriodNs(0));
    // Values that cannot fit in u64 must be rejected instead of trapping.
    try std.testing.expectError(PwmError.arg, p.setPeriod(1e30));
    try std.testing.expectError(PwmError.arg, p.setFrequency(1e-300));
    try std.testing.expectError(PwmError.arg, checkedU64FromFloat(std.math.inf(f64)));
    try std.testing.expectError(PwmError.arg, checkedU64FromFloat(std.math.nan(f64)));
}

test "checkedU64FromFloat accepts valid values" {
    try std.testing.expectEqual(@as(u64, 1_000_000), try checkedU64FromFloat(1e6));
    try std.testing.expectEqual(@as(u64, 0), try checkedU64FromFloat(0.0));
}
