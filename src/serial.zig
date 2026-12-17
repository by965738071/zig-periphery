//! Pure Zig Serial port implementation for Linux.
//!
//! Uses termios for configuration, poll() for reads with a timeout.
//! API mirrors the original C c-periphery serial module.
//!
//! Behaviour worth knowing (inherited from `collect_terminal/src/uart.zig`):
//!   * `openAdvanced` opens with O_NONBLOCK so `open()` can never block
//!     waiting for carrier detect, then clears the flag again: the
//!     descriptor is used blocking and every read is gated by poll().
//!   * The legacy TCSETS/TCGETS ioctls take the baud rate from CBAUD in
//!     c_cflag and ignore `ispeed`/`ospeed` (the kernel's struct termios
//!     has no such fields), so the rate is written into c_cflag *and* read
//!     back afterwards to confirm the driver accepted it.
//!   * `readWithGap` reads one whole frame: up to `timeout_ms` for the
//!     first byte, then `interval_ms` between bytes - this is what makes
//!     Modbus RTU responses arrive as a single buffer.
//!   * `writeAll` loops over short writes, `discardBuffers` throws away
//!     both queues the way the C drivers do on (re)connect.
//!
//! Linux only: every call goes through std.os.linux, no libc involved.

const std = @import("std");
const linux = std.os.linux;

// ============================================================================
// Error set
// ============================================================================
pub const SerialError = error{ arg, open, query, configure, io, close };

// ============================================================================
// Parity
// ============================================================================
pub const Parity = enum {
    none,
    odd,
    even,
};

// ============================================================================
// Linux termios constants (from asm-generic/termbits.h)
// ============================================================================
const TCGETS: u32 = 0x5401;
const TCSETS: u32 = 0x5402;
const TCSBRK: u32 = 0x5409; // tcdrain(): wait until queued output is sent
const TCFLSH: u32 = 0x540B; // flush the input/output queues
const TCIOFLUSH: u32 = 2; // ... of both directions, as the TCFLSH argument

// c_iflag bits
const IGNBRK: u32 = 0x0001;
const INPCK: u32 = 0x0010;
const ISTRIP: u32 = 0x0020;
const IXON: u32 = 0x0400;
const IXOFF: u32 = 0x1000;

// c_cflag bits
const CREAD: u32 = 0x0080;
// 0x0200 is PARODD, not CLOCAL - mixing them up silently turns even parity
// into odd parity and makes open() wait for the DCD modem line.
const CLOCAL: u32 = 0x0800;
const CSTOPB: u32 = 0x0040;
const PARENB: u32 = 0x0100;
const PARODD: u32 = 0x0200;
const CRTSCTS: u32 = 0x80000000;

// Character size bits (c_cflag)
const CS5: u32 = 0x0000;
const CS6: u32 = 0x0010;
const CS7: u32 = 0x0020;
const CS8: u32 = 0x0030;
const CSIZE: u32 = 0x0030;

// Baud rate field of c_cflag (CBAUD | CBAUDEX). This - not ispeed/ospeed -
// is what the legacy TCSETS/TCGETS ioctls read and write.
const CBAUD: u32 = 0x100F;

// Baud rate constants (from asm-generic/termbits.h), they are the CBAUD
// field values: B0..B38400 are 0x0000..0x000F, the higher rates set the
// CBAUDEX bit (0x1000) and number 1..F - do NOT use the PowerPC encoding
// (16..30), masking it with CBAUD silently yields a bogus low rate.
const B0: u32 = 0;
const B50: u32 = 1;
const B75: u32 = 2;
const B110: u32 = 3;
const B134: u32 = 4;
const B150: u32 = 5;
const B200: u32 = 6;
const B300: u32 = 7;
const B600: u32 = 8;
const B1200: u32 = 9;
const B1800: u32 = 10;
const B2400: u32 = 11;
const B4800: u32 = 12;
const B9600: u32 = 13;
const B19200: u32 = 14;
const B38400: u32 = 15;
const B57600: u32 = 0x1001;
const B115200: u32 = 0x1002;
const B230400: u32 = 0x1003;
const B460800: u32 = 0x1004;
const B500000: u32 = 0x1005;
const B576000: u32 = 0x1006;
const B921600: u32 = 0x1007;
const B1000000: u32 = 0x1008;
const B1152000: u32 = 0x1009;
const B1500000: u32 = 0x100A;
const B2000000: u32 = 0x100B;
const B2500000: u32 = 0x100C;
const B3000000: u32 = 0x100D;
const B3500000: u32 = 0x100E;
const B4000000: u32 = 0x100F;

// ioctl constants
const TIOCINQ: u32 = 0x541B;
// 0x541C is TIOCLINUX; asm-generic defines TIOCOUTQ as 0x5411.
const TIOCOUTQ: u32 = 0x5411;

// ============================================================================
// termios struct (simplified for Linux, matches struct termios kernel layout)
// ============================================================================
const Termios = extern struct {
    iflag: u32,
    oflag: u32,
    cflag: u32,
    lflag: u32,
    line: u8,
    cc: [19]u8,
    ispeed: u32,
    ospeed: u32,
};

// ============================================================================
// Serial handle
// ============================================================================
pub const Serial = struct {
    fd: i32,
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
    c_errno: i32 = 0,

    pub fn init() Serial {
        return .{ .fd = -1 };
    }

    /// Open serial port with default settings (8N1).
    pub fn open_port(self: *Serial, path: [*:0]const u8, baudrate: u32) SerialError!void {
        return self.openAdvanced(path, baudrate, 8, .none, 1, false, false);
    }

    /// Open serial port with full configuration.
    pub fn openAdvanced(
        self: *Serial,
        path: [*:0]const u8,
        baudrate: u32,
        databits: u32,
        parity: Parity,
        stopbits: u32,
        xonxoff: bool,
        rtscts: bool,
    ) SerialError!void {
        if (databits != 5 and databits != 6 and databits != 7 and databits != 8)
            return SerialError.arg;
        if (stopbits != 1 and stopbits != 2)
            return SerialError.arg;
        const baud_bits_i = baudrateToBits(baudrate);
        if (baud_bits_i < 0)
            return SerialError.arg;
        const baud_bits: u32 = @intCast(baud_bits_i);

        // Re-opening must not leak an already open descriptor.
        self.close_port() catch {};
        self.* = .{ .fd = -1 };

        // O_NONBLOCK: a blocking open() waits for the DCD modem line when
        // CLOCAL is off and can hang forever on a port without one. The flag
        // is cleared again right below, all reads go through poll().
        const orc = linux.open(path, .{ .ACCMODE = .RDWR, .NOCTTY = true, .NONBLOCK = true }, 0);
        if (linux.errno(orc) != .SUCCESS) {
            self.c_errno = errnoOf(orc);
            return self.setError("Opening serial port", error.open);
        }
        self.fd = @intCast(orc);

        const frc = linux.fcntl(self.fd, linux.F.SETFL, 0);
        if (linux.errno(frc) != .SUCCESS) {
            self.c_errno = errnoOf(frc);
            return self.abortOpen("Clearing O_NONBLOCK", error.configure);
        }

        // Get current termios
        var t: Termios = std.mem.zeroes(Termios);
        const trc = ioctlSimple(self.fd, TCGETS, @intFromPtr(&t));
        if (trc < 0) {
            self.c_errno = errnoOf(trc);
            return self.abortOpen("Getting serial port attributes", error.query);
        }

        applyLineSettings(&t, databits, parity, stopbits, xonxoff, rtscts);
        applyBaud(&t, baud_bits);

        // VMIN=1/VTIME=0: read() blocks until at least one byte arrived.
        // Every read is gated by poll() first, so this cannot hang.
        t.cc[@intFromEnum(linux.V.MIN)] = 1;
        t.cc[@intFromEnum(linux.V.TIME)] = 0;

        const src = ioctlSimple(self.fd, TCSETS, @intFromPtr(&t));
        if (src < 0) {
            self.c_errno = errnoOf(src);
            return self.abortOpen("Setting serial port attributes", error.configure);
        }

        // Start from clean queues, as DrivCommUartInit does.
        _ = ioctlSimple(self.fd, TCFLSH, TCIOFLUSH);

        // Read the settings back: drivers silently ignore rates they cannot
        // produce, so make sure CBAUD actually stuck.
        var applied: Termios = std.mem.zeroes(Termios);
        const arc = ioctlSimple(self.fd, TCGETS, @intFromPtr(&applied));
        if (arc < 0) {
            self.c_errno = errnoOf(arc);
            return self.abortOpen("Verifying serial port attributes", error.query);
        }
        if (applied.cflag & CBAUD != baud_bits) {
            _ = linux.close(self.fd);
            self.fd = -1;
            return self.setErrorFmt(
                "Setting serial port baudrate: requested {d}, driver reports {d}",
                .{ baudrate, bitsToBaudrate(applied.cflag & CBAUD) },
                error.configure,
            );
        }
    }

    /// Read from serial port with timeout (ms). -1 for no timeout.
    /// Returns 0 when nothing arrived before the timeout expired.
    pub fn read_port(self: *Serial, buf: []u8, timeout_ms: i32) SerialError!usize {
        try self.checkOpen();

        var pfd = linux.pollfd{ .fd = self.fd, .events = linux.POLL.IN, .revents = 0 };
        const prc = linux.poll(@ptrCast(&pfd), 1, timeout_ms);
        if (linux.errno(prc) != .SUCCESS) {
            self.c_errno = errnoOf(prc);
            return self.setError("poll() on serial port", error.io);
        }
        if (prc == 0) return 0; // timeout

        // The peer is gone: no data will ever arrive, report it instead of
        // blocking in read() (the C drivers treat it as a read error too).
        if (pfd.revents & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0) {
            self.c_errno = @intCast(@intFromEnum(if (pfd.revents & linux.POLL.NVAL != 0)
                linux.E.BADF
            else
                linux.E.IO));
            return self.setError("Serial port hung up", error.io);
        }

        const n = linux.read(self.fd, buf.ptr, buf.len);
        if (linux.errno(n) != .SUCCESS) {
            self.c_errno = errnoOf(n);
            return self.setError("Reading serial port", error.io);
        }
        // VMIN=1: a zero-length read means the other end hung up, not a
        // timeout - report it so callers can reconnect (uart.zig contract).
        if (n == 0 and buf.len != 0) {
            self.c_errno = @intCast(@intFromEnum(linux.E.IO));
            return self.setError("Serial port hung up", error.io);
        }
        return n;
    }

    /// Read one whole frame: wait up to `timeout_ms` for the first byte,
    /// then keep reading while bytes arrive within `interval_ms` of each
    /// other. Returns the bytes read, 0 when the first byte times out.
    /// A negative `timeout_ms` waits forever for the first byte; an
    /// `interval_ms` of 0 stops after the first chunk.
    pub fn readWithGap(self: *Serial, buf: []u8, timeout_ms: i32, interval_ms: i32) SerialError!usize {
        var total: usize = 0;
        var wait_ms = timeout_ms;
        while (total < buf.len) {
            const n = try self.read_port(buf[total..], wait_ms);
            if (n == 0) break; // timeout: either the first byte or a gap
            total += n;
            if (interval_ms == 0) break;
            wait_ms = interval_ms;
        }
        return total;
    }

    /// Write to serial port. A short write is possible, use `writeAll` to
    /// push the whole buffer out.
    pub fn write_port(self: *Serial, buf: []const u8) SerialError!usize {
        try self.checkOpen();
        const n = linux.write(self.fd, buf.ptr, buf.len);
        if (linux.errno(n) != .SUCCESS) {
            self.c_errno = errnoOf(n);
            return self.setError("Writing serial port", error.io);
        }
        return n;
    }

    /// Write all of `buf`, looping over short writes.
    pub fn writeAll(self: *Serial, buf: []const u8) SerialError!void {
        var off: usize = 0;
        while (off < buf.len) {
            const n = try self.write_port(buf[off..]);
            if (n == 0) {
                self.c_errno = 0;
                return self.setError("Writing serial port made no progress", error.io);
            }
            off += n;
        }
    }

    /// Flush output: wait until everything queued has been transmitted
    /// (tcdrain). Nothing is discarded, use `discardBuffers` for that.
    pub fn flush(self: *Serial) SerialError!void {
        try self.checkOpen();
        const rc = ioctlSimple(self.fd, TCSBRK, 1);
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Flushing serial port", error.io);
        }
    }

    /// Discard everything queued in both directions (TCIOFLUSH), the
    /// equivalent of the cache cleanup the C drivers do on (re)connect.
    pub fn discardBuffers(self: *Serial) SerialError!void {
        try self.checkOpen();
        const rc = ioctlSimple(self.fd, TCFLSH, TCIOFLUSH);
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Discarding serial port buffers", error.io);
        }
    }

    /// Get number of bytes waiting to be read.
    pub fn inputWaiting(self: *Serial) SerialError!u32 {
        try self.checkOpen();
        var count: u32 = 0;
        const rc = ioctlSimple(self.fd, TIOCINQ, @intFromPtr(&count));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("TIOCINQ query", error.query);
        }
        return count;
    }

    /// Get number of bytes waiting to be transmitted.
    pub fn outputWaiting(self: *Serial) SerialError!u32 {
        try self.checkOpen();
        var count: u32 = 0;
        const rc = ioctlSimple(self.fd, TIOCOUTQ, @intFromPtr(&count));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("TIOCOUTQ query", error.query);
        }
        return count;
    }

    /// Poll for data available.
    pub fn pollPort(self: *Serial, timeout_ms: i32) SerialError!bool {
        try self.checkOpen();
        var pfd = linux.pollfd{ .fd = self.fd, .events = linux.POLL.IN | linux.POLL.PRI, .revents = 0 };
        const rc = linux.poll(@ptrCast(&pfd), 1, timeout_ms);
        if (linux.errno(rc) != .SUCCESS) {
            self.c_errno = errnoOf(rc);
            return self.setError("Polling serial port", error.io);
        }
        if (rc == 0) return false;
        // poll() also reports these independently of the requested events.
        if (pfd.revents & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0) {
            self.c_errno = @intCast(@intFromEnum(if (pfd.revents & linux.POLL.NVAL != 0)
                linux.E.BADF
            else
                linux.E.IO));
            return self.setError("Serial port hung up", error.io);
        }
        return pfd.revents & (linux.POLL.IN | linux.POLL.PRI) != 0;
    }

    /// Close the serial port.
    pub fn close_port(self: *Serial) SerialError!void {
        if (self.fd < 0) return;
        const rc = linux.close(self.fd);
        self.fd = -1;
        if (linux.errno(rc) != .SUCCESS) {
            self.c_errno = errnoOf(rc);
            return self.setError("Closing serial port", error.close);
        }
    }

    // -- Getters (query current termios) --

    /// Baud rate the driver is currently configured with (from CBAUD).
    pub fn getBaudrate(self: *Serial) SerialError!u32 {
        try self.checkOpen();
        var t: Termios = std.mem.zeroes(Termios);
        const rc = ioctlSimple(self.fd, TCGETS, @intFromPtr(&t));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting serial port attributes", error.query);
        }
        // The kernel does not fill ispeed/ospeed on TCGETS, CBAUD is the
        // only place the rate survives.
        return bitsToBaudrate(t.cflag & CBAUD);
    }

    pub fn errmsg(self: *const Serial) [:0]const u8 {
        // setErrorFmt() always leaves a NUL in the buffer (the last byte is
        // never written), so the sentinel slice below is always in bounds.
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn tostring(self: *const Serial, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "Serial (fd={d})", .{self.fd});
    }

    // -- Private helpers --

    /// Record `msg` (plus errno, if one was captured) and return `err`.
    fn setError(self: *Serial, comptime msg: []const u8, err: SerialError) SerialError {
        return self.setErrorFmt(msg, .{}, err);
    }

    fn setErrorFmt(self: *Serial, comptime fmt: []const u8, args: anytype, err: SerialError) SerialError {
        @memset(&self.errmsg_buf, 0);
        var buf: [80]u8 = undefined;
        const msg: []const u8 = std.fmt.bufPrint(&buf, fmt, args) catch fmt;
        // The last byte of errmsg_buf is never written, it stays the
        // sentinel of the [:0] slice handed out by errmsg().
        const dst = self.errmsg_buf[0 .. self.errmsg_buf.len - 1];
        if (self.c_errno != 0) {
            _ = std.fmt.bufPrint(dst, "{s}: {s} [errno {d}]", .{
                msg,
                strerror(@intCast(self.c_errno)),
                self.c_errno,
            }) catch {};
        } else {
            _ = std.fmt.bufPrint(dst, "{s}", .{msg}) catch {};
        }
        self.errmsg_buf[self.errmsg_buf.len - 1] = 0;
        return err;
    }

    fn checkOpen(self: *Serial) SerialError!void {
        if (self.fd < 0) {
            self.c_errno = 0;
            return self.setError("Serial port is not open", error.io);
        }
    }

    /// Close the descriptor after a failed configuration step (c_errno must
    /// already be set by the caller) and report `msg` as `err`.
    fn abortOpen(self: *Serial, comptime msg: []const u8, err: SerialError) SerialError {
        _ = linux.close(self.fd);
        self.fd = -1;
        return self.setError(msg, err);
    }
};

// ============================================================================
// termios setup (pure, so it can be tested without a device)
// ============================================================================

/// Raw mode (no echo, no canonical processing, no output post-processing)
/// with CREAD + CLOCAL and the requested frame format.
fn applyLineSettings(
    t: *Termios,
    databits: u32,
    parity: Parity,
    stopbits: u32,
    xonxoff: bool,
    rtscts: bool,
) void {
    // c_iflag
    t.iflag = IGNBRK;
    if (parity != .none) t.iflag |= INPCK;
    if (parity != .none and databits != 8) t.iflag |= ISTRIP;
    if (xonxoff) t.iflag |= (IXON | IXOFF);

    // c_oflag
    t.oflag = 0;

    // c_lflag
    t.lflag = 0;

    // c_cflag
    t.cflag = CREAD | CLOCAL;

    // Databits
    t.cflag &= ~CSIZE;
    t.cflag |= switch (databits) {
        5 => CS5,
        6 => CS6,
        7 => CS7,
        else => CS8, // 8, the only value openAdvanced does not reject
    };

    // Parity
    switch (parity) {
        .none => {},
        .even => t.cflag |= PARENB,
        .odd => t.cflag |= (PARENB | PARODD),
    }

    // Stop bits
    if (stopbits == 2) t.cflag |= CSTOPB;

    // RTS/CTS
    if (rtscts) t.cflag |= CRTSCTS;
}

/// Put the baud rate into c_cflag's CBAUD field. The legacy TCSETS/TCGETS
/// ioctls ignore ispeed/ospeed, so this is what actually sets the rate.
fn applyBaud(t: *Termios, baud_bits: u32) void {
    t.cflag = (t.cflag & ~CBAUD) | (baud_bits & CBAUD);
    // Kept for struct consistency (glibc's tcsetattr fills these); the
    // legacy TCSETS path ignores them.
    t.ispeed = baud_bits;
    t.ospeed = baud_bits;
}

// ============================================================================
// Baud rate conversion
// ============================================================================

fn baudrateToBits(baudrate: u32) i32 {
    return switch (baudrate) {
        0 => B0,
        50 => B50,
        75 => B75,
        110 => B110,
        134 => B134,
        150 => B150,
        200 => B200,
        300 => B300,
        600 => B600,
        1200 => B1200,
        1800 => B1800,
        2400 => B2400,
        4800 => B4800,
        9600 => B9600,
        19200 => B19200,
        38400 => B38400,
        57600 => B57600,
        115200 => B115200,
        230400 => B230400,
        460800 => B460800,
        500000 => B500000,
        576000 => B576000,
        921600 => B921600,
        1000000 => B1000000,
        1152000 => B1152000,
        1500000 => B1500000,
        2000000 => B2000000,
        2500000 => B2500000,
        3000000 => B3000000,
        3500000 => B3500000,
        4000000 => B4000000,
        else => -1,
    };
}

fn bitsToBaudrate(bits: u32) u32 {
    return switch (bits) {
        B0 => 0,
        B50 => 50,
        B75 => 75,
        B110 => 110,
        B134 => 134,
        B150 => 150,
        B200 => 200,
        B300 => 300,
        B600 => 600,
        B1200 => 1200,
        B1800 => 1800,
        B2400 => 2400,
        B4800 => 4800,
        B9600 => 9600,
        B19200 => 19200,
        B38400 => 38400,
        B57600 => 57600,
        B115200 => 115200,
        B230400 => 230400,
        B460800 => 460800,
        B500000 => 500000,
        B576000 => 576000,
        B921600 => 921600,
        B1000000 => 1000000,
        B1152000 => 1152000,
        B1500000 => 1500000,
        B2000000 => 2000000,
        B2500000 => 2500000,
        B3000000 => 3000000,
        B3500000 => 3500000,
        B4000000 => 4000000,
        else => 0,
    };
}

// ============================================================================
// Helpers
// ============================================================================

fn ioctlSimple(fd: i32, request: u32, arg: usize) isize {
    return @bitCast(linux.ioctl(fd, request, arg));
}

/// errno encoded in a raw std.os.linux syscall return value (0 = success).
fn errnoOf(rc: anytype) i32 {
    return @intCast(@intFromEnum(linux.errno(rc)));
}

fn strerror(err: u32) []const u8 {
    return switch (err) {
        1 => "Operation not permitted",
        2 => "No such file or directory",
        3 => "No such process",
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

test "baudrateToBits: common baud rates" {
    try std.testing.expectEqual(@as(i32, 13), baudrateToBits(9600));
    try std.testing.expectEqual(@as(i32, 0x1002), baudrateToBits(115200));
    try std.testing.expectEqual(@as(i32, 0x1007), baudrateToBits(921600));
    try std.testing.expectEqual(@as(i32, 8), baudrateToBits(600));
    try std.testing.expectEqual(@as(i32, 0), baudrateToBits(0));
    // The high rates must carry CBAUDEX, otherwise CBAUD masks them down to
    // a bogus low rate (0x11 & 0x100F == 1 == B50).
    try std.testing.expectEqual(@as(u32, 0x1001), B57600);
    try std.testing.expectEqual(@as(u32, 0x100F), B4000000);
}

test "baudrateToBits: invalid baud rate returns -1" {
    try std.testing.expectEqual(@as(i32, -1), baudrateToBits(12345));
    try std.testing.expectEqual(@as(i32, -1), baudrateToBits(777));
}

test "bitsToBaudrate: common bit values" {
    try std.testing.expectEqual(@as(u32, 0), bitsToBaudrate(B0));
    try std.testing.expectEqual(@as(u32, 9600), bitsToBaudrate(B9600));
    try std.testing.expectEqual(@as(u32, 115200), bitsToBaudrate(B115200));
    try std.testing.expectEqual(@as(u32, 460800), bitsToBaudrate(B460800));
}

test "baudrate round-trip: baudrate -> bits -> baudrate" {
    const rates = [_]u32{ 0, 50, 75, 110, 300, 600, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 921600, 1000000, 1152000, 1500000, 2000000 };
    for (rates) |rate| {
        const bits = baudrateToBits(rate);
        try std.testing.expect(bits >= 0);
        try std.testing.expectEqual(rate, bitsToBaudrate(@intCast(bits)));
    }
}

test "Serial.init() creates default state" {
    const s = Serial.init();
    try std.testing.expectEqual(@as(i32, -1), s.fd);
    try std.testing.expectEqualStrings("", s.errmsg());
}

test "c_cflag constants match asm-generic/termbits.h" {
    // CLOCAL is 0x0800: 0x0200 is PARODD and 0x0080 is CREAD.
    try std.testing.expectEqual(@as(u32, 0x0800), CLOCAL);
    try std.testing.expectEqual(@as(u32, 0x0080), CREAD);
    try std.testing.expectEqual(@as(u32, 0x0200), PARODD);
    try std.testing.expectEqual(@as(u32, 0x0100), PARENB);
    // CBAUD | CBAUDEX, the field the legacy TCSETS/TCGETS ioctls use.
    try std.testing.expectEqual(@as(u32, 0x100F), CBAUD);
}

test "every baud constant fits inside the CBAUD field" {
    const rates = [_]u32{ 0, 50, 75, 110, 134, 150, 200, 300, 600, 1200, 1800, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000, 1152000, 1500000, 2000000, 2500000, 3000000, 3500000, 4000000 };
    for (rates) |rate| {
        const bits: u32 = @intCast(baudrateToBits(rate));
        // A bit outside CBAUD would be silently dropped by applyBaud.
        try std.testing.expectEqual(@as(u32, 0), bits & ~CBAUD);
        // ... and applyBaud must round-trip it through cflag.
        var t = std.mem.zeroes(Termios);
        applyBaud(&t, bits);
        try std.testing.expectEqual(bits, t.cflag & CBAUD);
        try std.testing.expectEqual(rate, bitsToBaudrate(t.cflag & CBAUD));
    }
}

test "applyLineSettings: raw 8N1 keeps CREAD and CLOCAL" {
    var t = std.mem.zeroes(Termios);
    applyLineSettings(&t, 8, .none, 1, false, false);

    try std.testing.expectEqual(@as(u32, 0), t.oflag); // no OPOST
    try std.testing.expectEqual(@as(u32, 0), t.lflag); // no ECHO/ICANON
    try std.testing.expect((t.cflag & CREAD) != 0);
    try std.testing.expect((t.cflag & CLOCAL) != 0); // not 0x0200!
    try std.testing.expectEqual(CS8, t.cflag & CSIZE);
    try std.testing.expectEqual(@as(u32, 0), t.cflag & PARENB);
    try std.testing.expectEqual(@as(u32, 0), t.cflag & CSTOPB);
    try std.testing.expectEqual(@as(u32, 0), t.cflag & CRTSCTS);
    try std.testing.expectEqual(@as(u32, 0), t.iflag & (IXON | IXOFF));
    try std.testing.expectEqual(@as(u32, 0), t.iflag & INPCK);
}

test "applyLineSettings: parity maps to PARENB/PARODD correctly" {
    var even = std.mem.zeroes(Termios);
    applyLineSettings(&even, 8, .even, 1, false, false);
    try std.testing.expect((even.cflag & PARENB) != 0);
    // The old CLOCAL=0x0200 bug set PARODD here, turning even into odd.
    try std.testing.expectEqual(@as(u32, 0), even.cflag & PARODD);
    try std.testing.expect((even.iflag & INPCK) != 0);

    var odd = std.mem.zeroes(Termios);
    applyLineSettings(&odd, 8, .odd, 1, false, false);
    try std.testing.expectEqual(PARENB | PARODD, odd.cflag & (PARENB | PARODD));

    var none = std.mem.zeroes(Termios);
    applyLineSettings(&none, 8, .none, 1, false, false);
    try std.testing.expectEqual(@as(u32, 0), none.cflag & (PARENB | PARODD));
    try std.testing.expectEqual(@as(u32, 0), none.iflag & INPCK);
}

test "applyLineSettings: data/stop bits and flow control" {
    var t = std.mem.zeroes(Termios);
    applyLineSettings(&t, 7, .none, 2, true, true);
    try std.testing.expectEqual(CS7, t.cflag & CSIZE);
    try std.testing.expect((t.cflag & CSTOPB) != 0);
    try std.testing.expect((t.cflag & CRTSCTS) != 0);
    try std.testing.expectEqual(@as(u32, IXON | IXOFF), t.iflag & (IXON | IXOFF));

    var p = std.mem.zeroes(Termios);
    applyLineSettings(&p, 7, .odd, 1, false, false);
    try std.testing.expectEqual(CS7, p.cflag & CSIZE);
    // Parity with fewer than 8 data bits needs the high bit stripped.
    try std.testing.expect((p.iflag & ISTRIP) != 0);

    var six = std.mem.zeroes(Termios);
    applyLineSettings(&six, 6, .none, 1, false, false);
    try std.testing.expectEqual(CS6, six.cflag & CSIZE);
}

test "applyBaud writes CBAUD without touching the rest of c_cflag" {
    var t = std.mem.zeroes(Termios);
    applyLineSettings(&t, 8, .none, 1, false, false);
    const other_bits = t.cflag & ~CBAUD;

    applyBaud(&t, B115200);
    try std.testing.expectEqual(B115200, t.cflag & CBAUD);
    try std.testing.expectEqual(other_bits, t.cflag & ~CBAUD);
    try std.testing.expectEqual(B115200, t.ispeed);
    try std.testing.expectEqual(B115200, t.ospeed);

    // A second call replaces the rate instead of accumulating bits.
    applyBaud(&t, B9600);
    try std.testing.expectEqual(B9600, t.cflag & CBAUD);
    try std.testing.expectEqual(other_bits, t.cflag & ~CBAUD);
}

test "errnoOf: decodes packed syscall returns" {
    // A failed syscall reports -errno, a success reports the raw value.
    try std.testing.expectEqual(@as(i32, 2), errnoOf(@as(usize, @bitCast(@as(isize, -2)))));
    try std.testing.expectEqual(@as(i32, 9), errnoOf(@as(usize, @bitCast(@as(isize, -9)))));
    try std.testing.expectEqual(@as(i32, 0), errnoOf(@as(usize, 0)));
    try std.testing.expectEqual(@as(i32, 2), errnoOf(@as(isize, -2)));
    try std.testing.expectEqual(@as(i32, 0), errnoOf(@as(isize, 4096)));
}

test "strerror: known codes, errno tag names, unknown codes" {
    try std.testing.expectEqualStrings("Permission denied", strerror(13));
    try std.testing.expectEqualStrings("No such file or directory", strerror(2));
    try std.testing.expectEqualStrings("Inappropriate ioctl for device", strerror(25));
    // Not in the table: fall back to the std.os.linux.E tag name.
    try std.testing.expect(!std.mem.eql(u8, strerror(28), "Unknown error"));
    try std.testing.expectEqualStrings("Unknown error", strerror(9999));
    try std.testing.expectEqualStrings("Unknown error", strerror(0xFFFF_FFFF));
}

test "setError records the message and keeps a NUL terminator" {
    var s = Serial.init();
    const opened: SerialError!void = s.setError("Opening serial port", error.open);
    try std.testing.expectError(error.open, opened);
    try std.testing.expect(std.mem.indexOf(u8, s.errmsg(), "Opening serial port") != null);
    // errmsg() hands out a sentinel slice, the byte after it must be 0.
    try std.testing.expectEqual(@as(u8, 0), s.errmsg()[s.errmsg().len]);

    var with_errno = Serial.init();
    with_errno.c_errno = 2;
    const queried: SerialError!void = with_errno.setError("Getting serial port attributes", error.query);
    try std.testing.expectError(error.query, queried);
    try std.testing.expect(std.mem.indexOf(u8, with_errno.errmsg(), "No such file or directory") != null);
    try std.testing.expect(std.mem.indexOf(u8, with_errno.errmsg(), "errno 2") != null);
}

test "setErrorFmt: formats arguments into the message" {
    var s = Serial.init();
    const configured: SerialError!void = s.setErrorFmt("requested {d}, driver reports {d}", .{ 115200, 9600 }, error.configure);
    try std.testing.expectError(error.configure, configured);
    try std.testing.expectEqualStrings("requested 115200, driver reports 9600", s.errmsg());
}

test "closed port operations fail with a message instead of a raw EBADF" {
    var s = Serial.init();
    var buf: [8]u8 = undefined;

    try std.testing.expectError(error.io, s.read_port(&buf, 0));
    try std.testing.expect(std.mem.indexOf(u8, s.errmsg(), "not open") != null);
    try std.testing.expectError(error.io, s.readWithGap(&buf, 0, 0));
    try std.testing.expectError(error.io, s.write_port("hi"));
    try std.testing.expectError(error.io, s.writeAll("hi"));
    try std.testing.expectError(error.io, s.flush());
    try std.testing.expectError(error.io, s.discardBuffers());
    try std.testing.expectError(error.io, s.inputWaiting());
    try std.testing.expectError(error.io, s.outputWaiting());
    try std.testing.expectError(error.io, s.pollPort(0));
    try std.testing.expectError(error.io, s.getBaudrate());
    // Closing a port that was never opened is a no-op.
    try s.close_port();
}

test "TIOCINQ and TIOCOUTQ ioctl constants" {
    try std.testing.expectEqual(@as(u32, 0x541B), TIOCINQ);
    // 0x541C is TIOCLINUX, not TIOCOUTQ.
    try std.testing.expectEqual(@as(u32, 0x5411), TIOCOUTQ);
}

test "TCGETS and TCSETS ioctl constants" {
    try std.testing.expectEqual(@as(u32, 0x5401), TCGETS);
    try std.testing.expectEqual(@as(u32, 0x5402), TCSETS);
    try std.testing.expectEqual(@as(u32, 0x5409), TCSBRK);
    try std.testing.expectEqual(@as(u32, 0x540B), TCFLSH);
}
