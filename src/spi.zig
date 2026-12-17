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
// Not `comptime` on purpose: SPI_IOC_MESSAGE() needs a runtime length.
fn _IOW(t: u8, nr: u8, size: u32) u32 {
    return (@as(u32, 1) << 30) | (size << 16) | (@as(u32, t) << 8) | nr;
}

fn _IOR(t: u8, nr: u8, size: u32) u32 {
    return (@as(u32, 2) << 30) | (size << 16) | (@as(u32, t) << 8) | nr;
}

// The command numbers come from linux/spi/spidev.h: MODE is nr=1 and
// MODE32 is nr=5. nr=0 belongs to SPI_IOC_MESSAGE(); using it for mode
// ioctls makes spidev reject every request with -EINVAL.
pub const SPI_IOC_WR_MODE: u32 = _IOW(SPI_IOC_MAGIC, 1, 1);
pub const SPI_IOC_RD_MODE: u32 = _IOR(SPI_IOC_MAGIC, 1, 1);
pub const SPI_IOC_WR_MODE32: u32 = _IOW(SPI_IOC_MAGIC, 5, 4);
pub const SPI_IOC_RD_MODE32: u32 = _IOR(SPI_IOC_MAGIC, 5, 4);
pub const SPI_IOC_WR_BITS_PER_WORD: u32 = _IOW(SPI_IOC_MAGIC, 3, 1);
pub const SPI_IOC_RD_BITS_PER_WORD: u32 = _IOR(SPI_IOC_MAGIC, 3, 1);
pub const SPI_IOC_WR_MAX_SPEED_HZ: u32 = _IOW(SPI_IOC_MAGIC, 4, 4);
pub const SPI_IOC_RD_MAX_SPEED_HZ: u32 = _IOR(SPI_IOC_MAGIC, 4, 4);
pub const SPI_IOC_WR_LSB_FIRST: u32 = _IOW(SPI_IOC_MAGIC, 2, 1);
pub const SPI_IOC_RD_LSB_FIRST: u32 = _IOR(SPI_IOC_MAGIC, 2, 1);

fn SPI_IOC_MESSAGE(n: u32) u32 {
    // Kernel: #define SPI_IOC_MESSAGE(N) _IOW(SPI_IOC_MAGIC, 0, char[SPI_MSGSIZE(N)])
    // spidev_get_ioc_message() explicitly requires _IOC_DIR == _IOC_WRITE.
    return _IOW(SPI_IOC_MAGIC, 0, @sizeOf(SpiIocTransfer) * n);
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
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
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
        // Only CPOL/CPHA (plus the extra flags the caller passes) belong here.
        if (mode & ~@as(u8, SPI_CPHA | SPI_CPOL) != 0) return SpiError.arg;
        if (bits_per_word == 0 or bits_per_word > 32) return SpiError.arg;

        // Re-opening must not leak an already open descriptor.
        self.close() catch {};
        self.* = .{ .fd = -1 };

        const rc = linux.open(path, .{ .ACCMODE = .RDWR }, 0);
        if (linux.errno(rc) != .SUCCESS) {
            self.c_errno = errnoOf(rc);
            return self.setError("Opening SPI device", error.open);
        }
        self.fd = @intCast(rc);

        // Apply the requested settings; if any of them fails the half-open
        // device must not be left behind.
        self.applyConfig(mode, max_speed, bit_order, bits_per_word, extra_flags) catch |err| {
            const fd = self.fd;
            self.fd = -1;
            _ = linux.close(fd);
            return err;
        };
    }

    fn applyConfig(self: *Spi, mode: u8, max_speed: u32, bit_order: BitOrder, bits_per_word: u8, extra_flags: u32) SpiError!void {
        // Set mode
        if (extra_flags > 0xff) {
            var data32: u32 = mode | (if (bit_order == .lsb_first) @as(u32, SPI_LSB_FIRST) else 0) | extra_flags;
            try self.writeIoctl(SPI_IOC_WR_MODE32, @intFromPtr(&data32), "Setting SPI mode");
        } else {
            var data8: u8 = mode | (if (bit_order == .lsb_first) SPI_LSB_FIRST else 0) | @as(u8, @truncate(extra_flags));
            try self.writeIoctl(SPI_IOC_WR_MODE, @intFromPtr(&data8), "Setting SPI mode");
        }

        // Set max speed
        var speed: u32 = max_speed;
        try self.writeIoctl(SPI_IOC_WR_MAX_SPEED_HZ, @intFromPtr(&speed), "Setting SPI max speed");

        // Set bits per word
        var bpw: u8 = bits_per_word;
        try self.writeIoctl(SPI_IOC_WR_BITS_PER_WORD, @intFromPtr(&bpw), "Setting SPI bits per word");
    }

    /// Close the SPI device.
    pub fn close(self: *Spi) SpiError!void {
        if (self.fd < 0) return;
        const fd = self.fd;
        self.fd = -1;
        const rc = linux.close(fd);
        if (linux.errno(rc) != .SUCCESS) {
            self.c_errno = errnoOf(rc);
            return self.setError("Closing SPI device", error.close);
        }
        self.c_errno = 0;
    }

    /// Simple transfer: send `txbuf` and receive into `rxbuf`.
    pub fn transfer(self: *Spi, txbuf: ?[*]const u8, rxbuf: ?[*]u8, len: usize) SpiError!void {
        try self.checkOpen();
        if (len > std.math.maxInt(u32)) return SpiError.arg;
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
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("SPI transfer", error.transfer);
        }
        // spidev reports the total number of bytes clocked out.
        if (@as(usize, @intCast(rc)) != len) {
            self.c_errno = 0;
            return self.setError("SPI transfer made no progress or was cut short", error.transfer);
        }
    }

    /// Advanced transfer with multiple messages.
    pub fn transferAdvanced(self: *Spi, msgs: []const SpiMsg) SpiError!void {
        try self.checkOpen();
        // Allocate transfer structs on a fixed buffer (max 16 messages)
        if (msgs.len > 16) return SpiError.arg;
        if (msgs.len == 0) return;

        var xfers: [16]SpiIocTransfer = undefined;
        for (msgs[0..msgs.len], 0..) |msg, i| {
            if (msg.len > std.math.maxInt(u32)) return SpiError.arg;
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
            self.c_errno = errnoOf(rc);
            return self.setError("SPI transfer", error.transfer);
        }
    }

    // -- Getters --

    pub fn getMode(self: *Spi) SpiError!u8 {
        try self.checkOpen();
        var data8: u8 = 0;
        const rc = ioctlSimple(self.fd, SPI_IOC_RD_MODE, @intFromPtr(&data8));
            if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting SPI mode", error.query);
        }
        return data8 & (SPI_CPHA | SPI_CPOL);
    }

    pub fn getMaxSpeed(self: *Spi) SpiError!u32 {
        try self.checkOpen();
        var data32: u32 = 0;
        const rc = ioctlSimple(self.fd, SPI_IOC_RD_MAX_SPEED_HZ, @intFromPtr(&data32));
            if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting SPI max speed", error.query);
        }
        return data32;
    }

    pub fn getBitOrder(self: *Spi) SpiError!BitOrder {
        try self.checkOpen();
        var data8: u8 = 0;
        const rc = ioctlSimple(self.fd, SPI_IOC_RD_LSB_FIRST, @intFromPtr(&data8));
            if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting SPI bit order", error.query);
        }
        return if (data8 != 0) .lsb_first else .msb_first;
    }

    pub fn getBitsPerWord(self: *Spi) SpiError!u8 {
        try self.checkOpen();
        var data8: u8 = 0;
        const rc = ioctlSimple(self.fd, SPI_IOC_RD_BITS_PER_WORD, @intFromPtr(&data8));
            if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting SPI bits per word", error.query);
        }
        return data8;
    }

    // -- Setters --

    pub fn setMode(self: *Spi, mode: u8) SpiError!void {
        try self.checkOpen();
        if (mode & ~@as(u8, SPI_CPHA | SPI_CPOL) != 0) return SpiError.arg;
        var data8: u8 = 0;
        const rc = ioctlSimple(self.fd, SPI_IOC_RD_MODE, @intFromPtr(&data8));
            if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting SPI mode", error.query);
        }
        data8 &= ~(SPI_CPHA | SPI_CPOL);
        data8 |= mode;
        try self.writeIoctl(SPI_IOC_WR_MODE, @intFromPtr(&data8), "Setting SPI mode");
    }

    pub fn setMaxSpeed(self: *Spi, max_speed: u32) SpiError!void {
        try self.checkOpen();
        var speed = max_speed;
        try self.writeIoctl(SPI_IOC_WR_MAX_SPEED_HZ, @intFromPtr(&speed), "Setting SPI max speed");
    }

    pub fn setBitOrder(self: *Spi, bit_order: BitOrder) SpiError!void {
        try self.checkOpen();
        var data8: u8 = if (bit_order == .lsb_first) 1 else 0;
        try self.writeIoctl(SPI_IOC_WR_LSB_FIRST, @intFromPtr(&data8), "Setting SPI bit order");
    }

    pub fn setBitsPerWord(self: *Spi, bits: u8) SpiError!void {
        try self.checkOpen();
        if (bits == 0 or bits > 32) return SpiError.arg;
        var bpw = bits;
        try self.writeIoctl(SPI_IOC_WR_BITS_PER_WORD, @intFromPtr(&bpw), "Setting SPI bits per word");
    }

    pub fn getErrno(self: *const Spi) i32 {
        return self.c_errno;
    }

    pub fn errmsg(self: *const Spi) [:0]const u8 {
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn tostring(self: *const Spi, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "SPI (fd={d})", .{self.fd});
    }

    // -- Private helpers --

    fn checkOpen(self: *Spi) SpiError!void {
        self.c_errno = 0;
        if (self.fd < 0)
            return self.setError("Invalid operation: SPI device not open", error.open);
    }

    /// Run a write ioctl, recording errno on failure.
    fn writeIoctl(self: *Spi, request: u32, arg: usize, comptime msg: []const u8) SpiError!void {
        const rc = ioctlSimple(self.fd, request, arg);
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError(msg, error.configure);
        }
        self.c_errno = 0;
    }

    fn setError(self: *Spi, comptime msg: []const u8, err: SpiError) SpiError {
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
};

// ============================================================================
// Helpers
// ============================================================================

fn ioctlSimple(fd: i32, request: u32, arg: usize) isize {
    return @bitCast(linux.ioctl(fd, request, arg));
}

/// Decode the errno packed into a raw syscall return value.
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
        25 => "Inappropriate ioctl for device",
        32 => "Broken pipe",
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

test "SPI mode ioctl numbers match spidev.h" {
    // linux/spi/spidev.h uses nr=1 for MODE and nr=5 for MODE32.
    try std.testing.expectEqual(@as(u32, 1), SPI_IOC_WR_MODE & 0xff);
    try std.testing.expectEqual(@as(u32, 1), SPI_IOC_RD_MODE & 0xff);
    try std.testing.expectEqual(@as(u32, 5), SPI_IOC_WR_MODE32 & 0xff);
    try std.testing.expectEqual(@as(u32, 5), SPI_IOC_RD_MODE32 & 0xff);
    // _IOW: dir bits = 1 (write); _IOR: dir bits = 2 (read).
    try std.testing.expectEqual(@as(u32, 1), (SPI_IOC_WR_MODE >> 30) & 0x3);
    try std.testing.expectEqual(@as(u32, 2), (SPI_IOC_RD_MODE >> 30) & 0x3);
}

test "SPI_IOC_MESSAGE is a write-only ioctl with nr=0" {
    const msg1 = SPI_IOC_MESSAGE(1);
    try std.testing.expectEqual(@as(u32, 1), (msg1 >> 30) & 0x3);
    try std.testing.expectEqual(@as(u8, 0), @as(u8, @truncate(msg1)));
    try std.testing.expectEqual(@as(usize, 32), (msg1 >> 16) & 0x3fff);
}
