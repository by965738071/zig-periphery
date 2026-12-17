//! Pure Zig I2C implementation for Linux, replacing the C c-periphery i2c module.
//!
//! Uses `std.os.linux` raw syscalls with no C headers.
//! API mirrors the original C interface with Zig error unions.

const std = @import("std");
const linux = std.os.linux;

// ============================================================================
// Linux I2C ioctl command codes (from linux/i2c-dev.h)
// ============================================================================
pub const I2C_SLAVE: u32 = 0x0703;
pub const I2C_SLAVE_FORCE: u32 = 0x0706;
pub const I2C_FUNCS: u32 = 0x0705;
pub const I2C_RDWR: u32 = 0x0707;
pub const I2C_SMBUS: u32 = 0x0720;

// ============================================================================
// I2C message flags (from linux/i2c.h)
// ============================================================================
pub const I2C_M_RD: u16 = 0x0001;
pub const I2C_M_TEN: u16 = 0x0010;
pub const I2C_M_NOSTART: u16 = 0x4000;
pub const I2C_M_IGNORE_NAK: u16 = 0x1000;
pub const I2C_M_NO_RD_ACK: u16 = 0x0800;
pub const I2C_M_REV_DIR_ADDR: u16 = 0x2000;
pub const I2C_M_STOP: u16 = 0x8000;

// ============================================================================
// I2C function capability (from linux/i2c.h)
// ============================================================================
const I2C_FUNC_I2C: u64 = 0x00000001;

// ============================================================================
// Error set — maps 1:1 to the C i2c_error_code enum
// ============================================================================
pub const I2cError = error{
    Open,
    Query,
    NotSupported,
    Transfer,
    Close,
};

// ============================================================================
// I2C message — matches kernel struct i2c_msg layout exactly (extern struct)
// ============================================================================
pub const I2cMsg = extern struct {
    addr: u16,
    flags: u16,
    len: u16,
    buf: [*]u8,
};

// I2C RDWR ioctl data — matches kernel struct i2c_rdwr_ioctl_data layout
const I2cRdwrData = extern struct {
    msgs: [*]const I2cMsg,
    nmsgs: u32,
};

// ============================================================================
// I2C handle
// ============================================================================
pub const I2c = struct {
    fd: i32,
    c_errno: i32,
    errmsg_buf: [96]u8,
    allocator: std.mem.Allocator,

    /// Allocate a new I2C handle. Caller must call `deinit` to release.
    pub fn init(allocator: std.mem.Allocator) !*I2c {
        const self = try allocator.create(I2c);
        self.* = .{
            .fd = -1,
            .c_errno = 0,
            .errmsg_buf = @splat(0),
            .allocator = allocator,
        };
        return self;
    }

    /// Close the device (if open) and free the handle.
    pub fn deinit(self: *I2c) !void {
        // Always release the handle, even if close() reports an error.
        defer self.allocator.destroy(self);
        try self.close();
    }

    /// Open an I2C device at `path` (e.g. "/dev/i2c-1").
    pub fn open(self: *I2c, path: [*:0]const u8) I2cError!void {
        // Re-opening must not leak the previous descriptor, and any errno
        // left behind by a failed close() must not leak into the next message.
        self.close() catch {};
        self.fd = -1;
        self.c_errno = 0;
        @memset(&self.errmsg_buf, 0);

        // Open device read-write
        const fd_rc = linux.open(path, .{ .ACCMODE = .RDWR }, 0);
        const fd_signed: isize = @bitCast(fd_rc);
        if (fd_signed < 0) {
            const err: i32 = @intCast(-fd_signed);
            self.c_errno = err;
            self.setErrMsg("Opening I2C device \"{s}\"", .{path}, err);
            return error.Open;
        }
        self.fd = @intCast(fd_signed);

        // Query supported functions via ioctl(I2C_FUNCS)
        var supported_funcs: u64 = 0;
        const func_rc = linux.ioctl(
            self.fd,
            I2C_FUNCS,
            @intFromPtr(&supported_funcs),
        );
        const func_signed: isize = @bitCast(func_rc);
        if (func_signed < 0) {
            const err: i32 = @intCast(-func_signed);
            self.c_errno = err;
            _ = linux.close(self.fd);
            self.fd = -1;
            self.setErrMsg("Querying I2C functions", .{}, err);
            return error.Query;
        }

        if (supported_funcs & I2C_FUNC_I2C == 0) {
            _ = linux.close(self.fd);
            self.fd = -1;
            self.setErrMsgNo("I2C not supported on {s}", .{path});
            return error.NotSupported;
        }
    }

    /// Perform an I2C transfer with the given messages.
    ///
    /// The caller owns the `msgs` slice and the buffers referenced by each
    /// message's `buf` pointer.  For read messages the kernel writes into
    /// `buf`; for write messages the kernel reads from `buf`.
    pub fn transfer(self: *I2c, msgs: []const I2cMsg) I2cError!void {
        if (self.fd < 0) {
            self.c_errno = 0;
            self.setErrMsgNo("Invalid operation: I2C device not open", .{});
            return error.Transfer;
        }
        if (msgs.len == 0) return;
        if (msgs.len > std.math.maxInt(u32)) return error.Transfer;

        var rdwr_data = I2cRdwrData{
            .msgs = msgs.ptr,
            .nmsgs = @intCast(msgs.len),
        };

        const rc = linux.ioctl(
            self.fd,
            I2C_RDWR,
            @intFromPtr(&rdwr_data),
        );
        const signed: isize = @bitCast(rc);
        if (signed < 0) {
            const err: i32 = @intCast(-signed);
            self.c_errno = err;
            self.setErrMsg("I2C transfer", .{}, err);
            return error.Transfer;
        }
    }

    /// Close the I2C device file descriptor.
    pub fn close(self: *I2c) I2cError!void {
        if (self.fd < 0) return;

        const rc = linux.close(self.fd);
        const signed: isize = @bitCast(rc);
        if (signed < 0) {
            const err: i32 = @intCast(-signed);
            self.c_errno = err;
            self.setErrMsg("Closing I2C device", .{}, err);
            self.fd = -1;
            return error.Close;
        }
        self.fd = -1;
    }

    /// Return the underlying file descriptor.
    pub fn getFd(self: *const I2c) i32 {
        return self.fd;
    }

    /// Return the Linux errno from the last failed operation.
    pub fn getErrno(self: *const I2c) i32 {
        return self.c_errno;
    }

    /// Return the human-readable error message from the last failed operation.
    pub fn getErrmsg(self: *const I2c) []const u8 {
        for (self.errmsg_buf, 0..) |ch, i| {
            if (ch == 0) return self.errmsg_buf[0..i];
        }
        return &self.errmsg_buf;
    }

    /// Format a string description of this handle into `buf`.
    pub fn tostring(self: *const I2c, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "I2C (fd={d})", .{self.fd});
    }

    // -- Private helpers --------------------------------------------------

    fn setErrMsg(
        self: *I2c,
        comptime fmt: []const u8,
        args: anytype,
        c_errno: i32,
    ) void {
        @memset(&self.errmsg_buf, 0);

        const base = if (std.fmt.bufPrint(&self.errmsg_buf, fmt, args)) |r|
            r.len
        else |_|
            @as(usize, 0);

        if (c_errno != 0 and base + 1 < self.errmsg_buf.len) {
            _ = std.fmt.bufPrint(
                self.errmsg_buf[base..],
                ": {s} [errno {d}]",
                .{ strerror(@intCast(c_errno)), c_errno },
            ) catch {};
        }
    }

    fn setErrMsgNo(
        self: *I2c,
        comptime fmt: []const u8,
        args: anytype,
    ) void {
        @memset(&self.errmsg_buf, 0);
        _ = std.fmt.bufPrint(&self.errmsg_buf, fmt, args) catch {};
    }
};

// ============================================================================
// Minimal strerror — covers common Linux errno values relevant to I2C
// ============================================================================
fn strerror(err: u32) []const u8 {
    return switch (err) {
        0 => "Success",
        1 => "Operation not permitted",
        2 => "No such file or directory",
        3 => "No such process",
        4 => "Interrupted system call",
        5 => "I/O error",
        6 => "No such device or address",
        7 => "Argument list too long",
        8 => "Exec format error",
        9 => "Bad file descriptor",
        10 => "No child processes",
        11 => "Resource temporarily unavailable",
        12 => "Out of memory",
        13 => "Permission denied",
        14 => "Bad address",
        16 => "Device or resource busy",
        19 => "No such device",
        22 => "Invalid argument",
        25 => "Inappropriate ioctl for device",
        27 => "File too large",
        28 => "No space left on device",
        30 => "Read-only file system",
        32 => "Broken pipe",
        38 => "Function not implemented",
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
test "I2cMsg layout matches kernel struct" {
    // kernel struct i2c_msg: u16 addr, u16 flags, u16 len, u8 *buf
    // On 64-bit: 2+2+2+pad(2)+8 = 16 bytes
    try std.testing.expectEqual(@as(usize, 16), @sizeOf(I2cMsg));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(I2cMsg, "addr"));
    try std.testing.expectEqual(@as(usize, 2), @offsetOf(I2cMsg, "flags"));
    try std.testing.expectEqual(@as(usize, 4), @offsetOf(I2cMsg, "len"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(I2cMsg, "buf"));
}

test "I2cRdwrData layout matches kernel struct" {
    // kernel struct i2c_rdwr_ioctl_data: struct i2c_msg *msgs, u32 nmsgs
    // On 64-bit: 8+4+pad(4) = 16 bytes
    try std.testing.expectEqual(@as(usize, 16), @sizeOf(I2cRdwrData));
}

test "strerror covers common errno values" {
    try std.testing.expectEqualStrings("Permission denied", strerror(13));
    try std.testing.expectEqualStrings("Invalid argument", strerror(22));
    try std.testing.expectEqualStrings("Unknown error", strerror(9999));
}

test "tostring formats correctly" {
    const i2c_ptr = try I2c.init(std.heap.page_allocator);
    defer i2c_ptr.allocator.destroy(i2c_ptr);
    i2c_ptr.fd = 3;
    const i2c = i2c_ptr;
    var buf: [32]u8 = undefined;
    const s = try i2c.tostring(&buf);
    try std.testing.expectEqualStrings("I2C (fd=3)", s);
}

// ============================================================================
// Additional Tests
// ============================================================================

test "I2C ioctl constants" {
    try std.testing.expectEqual(@as(u32, 0x0703), I2C_SLAVE);
    try std.testing.expectEqual(@as(u32, 0x0706), I2C_SLAVE_FORCE);
    try std.testing.expectEqual(@as(u32, 0x0705), I2C_FUNCS);
    try std.testing.expectEqual(@as(u32, 0x0707), I2C_RDWR);
    try std.testing.expectEqual(@as(u32, 0x0720), I2C_SMBUS);
}

test "I2C message flags" {
    try std.testing.expectEqual(@as(u16, 0x0001), I2C_M_RD);
    try std.testing.expectEqual(@as(u16, 0x0010), I2C_M_TEN);
    try std.testing.expectEqual(@as(u16, 0x4000), I2C_M_NOSTART);
    try std.testing.expectEqual(@as(u16, 0x1000), I2C_M_IGNORE_NAK);
}

test "I2c.init() creates default state" {
    const allocator = std.testing.allocator;
    const i2c = try I2c.init(allocator);
    defer i2c.allocator.destroy(i2c);
    try std.testing.expectEqual(@as(i32, -1), i2c.fd);
    try std.testing.expectEqual(@as(i32, 0), i2c.c_errno);
}

test "I2cError covers expected cases" {
    // Verify error set members exist by assigning them
    const e1: I2cError = I2cError.Open;
    const e2: I2cError = I2cError.Transfer;
    try std.testing.expect(e1 != e2);
}

test "strerror covers errno 5 (EIO)" {
    try std.testing.expectEqualStrings("I/O error", strerror(5));
}

test "strerror covers errno 13 (EACCES)" {
    try std.testing.expectEqualStrings("Permission denied", strerror(13));
}

test "strerror covers errno 22 (EINVAL)" {
    try std.testing.expectEqualStrings("Invalid argument", strerror(22));
}

test "I2C_FUNC_I2C constant" {
    try std.testing.expectEqual(@as(u64, 0x00000001), I2C_FUNC_I2C);
}
