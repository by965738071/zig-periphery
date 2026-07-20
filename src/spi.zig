//! Pure Zig SPI implementation for Linux.
//!
//! Uses ioctl on `/dev/spidevB.D`.
//! API mirrors the original C c-periphery SPI module.

const std = @import("std");
const linux = std.os.linux;

// ============================================================================
// SPI ioctl command codes (from linux/spi/spidev.h)
// ============================================================================
const SPI_IOC_MAGIC: u8 = 'k';

// SPI mode bits
pub const SPI_CPHA: u8 = 0x01;
pub const SPI_CPOL: u8 = 0x02;
pub const SPI_LSB_FIRST: u8 = 0x08;
pub const SPI_3WIRE: u8 = 0x10;
pub const SPI_NO_CS: u8 = 0x20;
pub const SPI_READY: u8 = 0x40;

// ioctl commands — _IOW/_IOR encoding:
// direction(2 bits) | size(14 bits) | type(8 bits) | nr(8 bits)
// _IOW = 1, _IOR = 2
fn _IOW(comptime t: u8, comptime nr: u8, comptime size: u32) u32 {
    return (1 << 30) | (@as(u32, size) << 16) | (@as(u32, t) << 8) | nr;
}

fn _IOR(comptime t: u8, comptime nr: u8, comptime size: u32) u32 {
    return (2 << 30) | (@as(u32, size) << 16) | (@as(u32, t) << 8) | nr;
}

fn _IOWR(comptime t: u8, comptime nr: u8, comptime size: u32) u32 {
    return (3 << 30) | (@as(u32, size) << 16) | (@as(u32, t) << 8) | nr;
}

pub const SPI_IOC_WR_MODE: u32 = _IOW(SPI_IOC_MAGIC, 0, 1);
pub const SPI_IOC_RD_MODE: u32 = _IOR(SPI_IOC_MAGIC, 0, 1);
pub const SPI_IOC_WR_MODE32: u32 = _IOW(SPI_IOC_MAGIC, 0, 4);
pub const SPI_IOC_RD_MODE32: u32 = _IOR(SPI_IOC_MAGIC, 0, 4);
pub const SPI_IOC_WR_BITS_PER_WORD: u32 = _IOW(SPI_IOC_MAGIC, 3, 1);
pub const SPI_IOC_RD_BITS_PER_WORD: u32 = _IOR(SPI_IOC_MAGIC, 3, 1);
pub const SPI_IOC_WR_MAX_SPEED_HZ: u32 = _IOW(SPI_IOC_MAGIC, 4, 4);
pub const SPI_IOC_RD_MAX_SPEED_HZ: u32 = _IOR(SPI_IOC_MAGIC, 4, 4);
pub const SPI_IOC_WR_LSB_FIRST: u32 = _IOW(SPI_IOC_MAGIC, 2, 1);
pub const SPI_IOC_RD_LSB_FIRST: u32 = _IOR(SPI_IOC_MAGIC, 2, 1);

fn SPI_IOC_MESSAGE(comptime n: u32) u32 {
    return _IOWR(SPI_IOC_MAGIC, 0, @sizeOf(SpiIocTransfer) * n);
}

// ============================================================================
// Error set
// ============================================================================
pub const SpiError = error{ arg, open, query, configure, transfer, close, unsupported };

// ============================================================================
// Bit order
// ============================================================================
pub const BitOrder = enum {
    msb_first,
    lsb_first,
};

// ============================================================================
// SPI ioctl transfer structure (matches kernel struct spi_ioc_transfer)
// ============================================================================
pub const SpiIocTransfer = extern struct {
    tx_buf: u64,
    rx_buf: u64,
    len: u32,
    speed_hz: u32,
    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8 = 0,
    rx_nbits: u8 = 0,
    word_delay_usecs: u8 = 0,
    pad: u8 = 0,
};

// ============================================================================
// SPI message for advanced transfer
// ============================================================================
pub const SpiMsg = struct {
    txbuf: ?[*]const u8,
    rxbuf: ?[*]u8,
    len: usize,
    deselect: bool = false,
    deselect_delay_us: u16 = 0,
    word_delay_us: u8 = 0,
};

// ============================================================================
// SPI handle
// ============================================================================
pub const Spi = struct {
    fd: i32,
    errmsg_buf: [96]u8 = @splat(0),// [_]u8{ 0 } ** 96,
    c_errno: i32 = 0,

    pub fn init() Spi {
        return .{ .fd = -1 };
    }

    /// Open SPI device with default settings (mode 0, MSB first, 8 bits per word).
    pub fn open(self: *Spi, path: [*:0]const u8, mode: u8, max_speed: u32) SpiError!void {
        return self.openAdvanced(path, mode, max_speed, .msb_first, 8, 0);
    }

    /// Open SPI device with full configuration.
    pub fn openAdvanced(
        self: *Spi,
        path: [*:0]const u8,
        mode: u8,
        max_speed: u32,
        bit_order: BitOrder,
        bits_per_word: u8,
        extra_flags: u32,
    ) SpiError!void {
        if (mode & ~0x3 != 0) return SpiError.arg;

        self.* = .{ .fd = -1 };

        const fd = linux.open(path, .{ .ACCMODE = .RDWR }, 0);
        const fd_isize: isize = @bitCast(fd);
        if (fd_isize < 0) {
            self.c_errno = @intCast(-fd_isize);
            return self.setError("Opening SPI device", .{});
        }
        self.fd = @intCast(fd_isize);

        // Set mode
        if (extra_flags > 0xff) {
            var data32: u32 = mode | (if (bit_order == .lsb_first) @as(u32, SPI_LSB_FIRST) else 0) | extra_flags;
            if (ioctlSimple(self.fd, SPI_IOC_WR_MODE32, @intFromPtr(&data32)) < 0) {
                const err = getErrnoRaw();
                _ = linux.close(self.fd);
                self.fd = -1;
                self.c_errno = err;
                return self.setError("Setting SPI mode", .{});
            }
        } else {
            var data8: u8 = mode | (if (bit_order == .lsb_first) SPI_LSB_FIRST else 0) | @as(u8, @truncate(extra_flags));
            if (ioctlSimple(self.fd, SPI_IOC_WR_MODE, @intFromPtr(&data8)) < 0) {
                const err = getErrnoRaw();
                _ = linux.close(self.fd);
                self.fd = -1;
                self.c_errno = err;
                return self.setError("Setting SPI mode", .{});
            }
        }

        // Set max speed
        var speed: u32 = max_speed;
        if (ioctlSimple(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, @intFromPtr(&speed)) < 0) {
            const err = getErrnoRaw();
            _ = linux.close(self.fd);
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Setting SPI max speed", .{});
        }

        // Set bits per word
        var bpw: u8 = bits_per_word;
        if (ioctlSimple(self.fd, SPI_IOC_WR_BITS_PER_WORD, @intFromPtr(&bpw)) < 0) {
            const err = getErrnoRaw();
            _ = linux.close(self.fd);
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Setting SPI bits per word", .{});
        }
    }

    /// Close the SPI device.
    pub fn close(self: *Spi) SpiError!void {
        if (self.fd < 0) return;
        if (linux.close(self.fd) < 0) {
            const err = getErrnoRaw();
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Closing SPI device", .{});
        }
        self.fd = -1;
    }

    /// Simple transfer: send `txbuf` and receive into `rxbuf`.
    pub fn transfer(self: *Spi, txbuf: ?[*]const u8, rxbuf: ?[*]u8, len: usize) SpiError!void {
        var xfer: SpiIocTransfer = .{
            .tx_buf = if (txbuf) |p| @intFromPtr(p) else 0,
            .rx_buf = if (rxbuf) |p| @intFromPtr(p) else 0,
            .len = @intCast(len),
            .speed_hz = 0,
            .delay_usecs = 0,
            .bits_per_word = 0,
            .cs_change = 0,
        };

        const rc = ioctlSimple(self.fd, SPI_IOC_MESSAGE(1), @intFromPtr(&xfer));
        if (rc < 1) {
            self.c_errno = getErrnoRaw();
            return self.setError("SPI transfer", .{});
        }
    }

    /// Advanced transfer with multiple messages.
    pub fn transferAdvanced(self: *Spi, msgs: []const SpiMsg) SpiError!void {
        // Allocate transfer structs on a fixed buffer (max 16 messages)
        if (msgs.len > 16) return SpiError.arg;

        var xfers: [16]SpiIocTransfer = undefined;
        for (msgs[0..msgs.len], 0..) |msg, i| {
            xfers[i] = .{
                .tx_buf = if (msg.txbuf) |p| @intFromPtr(p) else 0,
                .rx_buf = if (msg.rxbuf) |p| @intFromPtr(p) else 0,
                .len = @intCast(msg.len),
                .speed_hz = 0,
                .delay_usecs = msg.deselect_delay_us,
                .bits_per_word = 0,
                .cs_change = if (msg.deselect) 1 else 0,
                .word_delay_usecs = msg.word_delay_us,
            };
        }

        const rc = ioctlSimple(self.fd, SPI_IOC_MESSAGE(@intCast(msgs.len)), @intFromPtr(&xfers));
        if (rc < 0) {
            self.c_errno = getErrnoRaw();
            return self.setError("SPI transfer", .{});
        }
    }

    // -- Getters --

    pub fn getMode(self: *const Spi) SpiError!u8 {
        var data8: u8 = 0;
        if (ioctlSimple(self.fd, SPI_IOC_RD_MODE, @intFromPtr(&data8)) < 0)
            return self.setError("Getting SPI mode", .{});
        return data8 & (SPI_CPHA | SPI_CPOL);
    }

    pub fn getMaxSpeed(self: *const Spi) SpiError!u32 {
        var data32: u32 = 0;
        if (ioctlSimple(self.fd, SPI_IOC_RD_MAX_SPEED_HZ, @intFromPtr(&data32)) < 0)
            return self.setError("Getting SPI max speed", .{});
        return data32;
    }

    pub fn getBitOrder(self: *const Spi) SpiError!BitOrder {
        var data8: u8 = 0;
        if (ioctlSimple(self.fd, SPI_IOC_RD_LSB_FIRST, @intFromPtr(&data8)) < 0)
            return self.setError("Getting SPI bit order", .{});
        return if (data8 != 0) .lsb_first else .msb_first;
    }

    pub fn getBitsPerWord(self: *const Spi) SpiError!u8 {
        var data8: u8 = 0;
        if (ioctlSimple(self.fd, SPI_IOC_RD_BITS_PER_WORD, @intFromPtr(&data8)) < 0)
            return self.setError("Getting SPI bits per word", .{});
        return data8;
    }

    // -- Setters --

    pub fn setMode(self: *Spi, mode: u8) SpiError!void {
        if (mode & ~0x3 != 0) return SpiError.arg;
        var data8: u8 = 0;
        if (ioctlSimple(self.fd, SPI_IOC_RD_MODE, @intFromPtr(&data8)) < 0)
            return self.setError("Getting SPI mode", .{});
        data8 &= ~(SPI_CPHA | SPI_CPOL);
        data8 |= mode;
        if (ioctlSimple(self.fd, SPI_IOC_WR_MODE, @intFromPtr(&data8)) < 0)
            return self.setError("Setting SPI mode", .{});
    }

    pub fn setMaxSpeed(self: *Spi, max_speed: u32) SpiError!void {
        var speed = max_speed;
        if (ioctlSimple(self.fd, SPI_IOC_WR_MAX_SPEED_HZ, @intFromPtr(&speed)) < 0)
            return self.setError("Setting SPI max speed", .{});
    }

    pub fn setBitOrder(self: *Spi, bit_order: BitOrder) SpiError!void {
        var data8: u8 = if (bit_order == .lsb_first) 1 else 0;
        if (ioctlSimple(self.fd, SPI_IOC_WR_LSB_FIRST, @intFromPtr(&data8)) < 0)
            return self.setError("Setting SPI bit order", .{});
    }

    pub fn setBitsPerWord(self: *Spi, bits: u8) SpiError!void {
        var bpw = bits;
        if (ioctlSimple(self.fd, SPI_IOC_WR_BITS_PER_WORD, @intFromPtr(&bpw)) < 0)
            return self.setError("Setting SPI bits per word", .{});
    }

    pub fn getErrno(self: *const Spi) i32 {
        return self.c_errno;
    }

    pub fn errmsg(self: *const Spi) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    pub fn tostring(self: *const Spi, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "SPI (fd={d})", .{self.fd});
    }

    // -- Private helpers --

    fn setError(self: *Spi, comptime msg: []const u8, args: anytype) SpiError {
        @memset(&self.errmsg_buf, 0);
        _ = std.fmt.bufPrint(&self.errmsg_buf, msg, args) catch {};
        if (self.c_errno != 0) {
            const err_str = strerror(@intCast(self.c_errno));
            _ = std.fmt.bufPrint(
                &self.errmsg_buf,
                "{s}: {s} [errno {d}]",
                .{ msg, err_str, self.c_errno },
            ) catch {};
        }
        return error.configure;
    }
};

// ============================================================================
// Helpers
// ============================================================================

fn ioctlSimple(fd: i32, request: u32, arg: usize) isize {
    return @bitCast(linux.ioctl(fd, request, arg));
}

fn getErrnoRaw() i32 {
    return @intCast(@as(isize, @bitCast(linux.E.INTR))); // fallback
}

fn strerror(err: u32) []const u8 {
    return switch (err) {
        1 => "Operation not permitted",
        2 => "No such file or directory",
        5 => "I/O error",
        6 => "No such device or address",
        9 => "Bad file descriptor",
        13 => "Permission denied",
        14 => "Bad address",
        16 => "Device or resource busy",
        19 => "No such device",
        22 => "Invalid argument",
        25 => "Inappropriate ioctl for device",
        else => "Unknown error",
    };
}

// ============================================================================
// Tests
// ============================================================================

test "SPI ioctl constants" {
    // SPI mode bits
    try std.testing.expectEqual(@as(u8, 0x01), SPI_CPHA);
    try std.testing.expectEqual(@as(u8, 0x02), SPI_CPOL);
    try std.testing.expectEqual(@as(u8, 0x08), SPI_LSB_FIRST);
    try std.testing.expectEqual(@as(u8, 0x20), SPI_NO_CS);

    // SPI mode 0-3
    try std.testing.expectEqual(@as(u8, 0x00), 0); // mode 0: CPOL=0, CPHA=0
    try std.testing.expectEqual(@as(u8, 0x01), SPI_CPHA); // mode 1
    try std.testing.expectEqual(@as(u8, 0x02), SPI_CPOL); // mode 2
    try std.testing.expectEqual(@as(u8, 0x03), SPI_CPHA | SPI_CPOL); // mode 3
}

test "SpiIocTransfer layout" {
    // Should be 32 bytes on 64-bit
    try std.testing.expectEqual(@as(usize, 32), @sizeOf(SpiIocTransfer));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(SpiIocTransfer, "tx_buf"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(SpiIocTransfer, "rx_buf"));
    try std.testing.expectEqual(@as(usize, 16), @offsetOf(SpiIocTransfer, "len"));
    try std.testing.expectEqual(@as(usize, 20), @offsetOf(SpiIocTransfer, "speed_hz"));
}

test "Spi.init() creates default state" {
    const s = Spi.init();
    try std.testing.expectEqual(@as(i32, -1), s.fd);
}

test "SPI_IOC_MESSAGE computed correctly" {
    // SPI_IOC_MESSAGE(1) should be _IOWR('k', 0, sizeof(SpiIocTransfer))
    const msg1 = SPI_IOC_MESSAGE(1);
    try std.testing.expect(msg1 != 0);
    // Higher number should produce larger ioctl value
    const msg2 = SPI_IOC_MESSAGE(2);
    try std.testing.expect(msg2 > msg1);
}

test "SPI_IOC_WR_MODE is write ioctl" {
    // _IOW: dir bits = 1 (write)
    const dir = (SPI_IOC_WR_MODE >> 30) & 0x3;
    try std.testing.expectEqual(@as(u32, 1), dir);
}

test "SPI_IOC_RD_MODE is read ioctl" {
    // _IOR: dir bits = 2 (read)
    const dir = (SPI_IOC_RD_MODE >> 30) & 0x3;
    try std.testing.expectEqual(@as(u32, 2), dir);
}
