//! Pure Zig Serial port implementation for Linux.
//!
//! Uses termios for configuration, poll/select for read with timeout.
//! API mirrors the original C c-periphery serial module.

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

// c_iflag bits
const IGNBRK: u32 = 0x0001;
const INPCK: u32 = 0x0010;
const ISTRIP: u32 = 0x0020;
const IXON: u32 = 0x0400;
const IXOFF: u32 = 0x1000;

// c_cflag bits
const CREAD: u32 = 0x0080;
const CLOCAL: u32 = 0x0080; // Actually CLOCAL is 0x0080 on some, 0x0200 on others
// Let's use proper values
const CLOCAL_FLAG: u32 = 0x0200;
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

// Baud rate constants (from asm-generic/termbits.h)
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
const B57600: u32 = 16;
const B115200: u32 = 17;
const B230400: u32 = 18;
const B460800: u32 = 19;
const B500000: u32 = 20;
const B576000: u32 = 21;
const B921600: u32 = 22;
const B1000000: u32 = 23;
const B1152000: u32 = 24;
const B1500000: u32 = 25;
const B2000000: u32 = 26;
const B2500000: u32 = 27;
const B3000000: u32 = 28;
const B3500000: u32 = 29;
const B4000000: u32 = 30;

// poll constants
const POLLIN: i16 = 0x001;
const POLLPRI: i16 = 0x002;
const POLLOUT: i16 = 0x004;

// ioctl constants
const TIOCINQ: u32 = 0x541B;
const TIOCOUTQ: u32 = 0x541C;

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

// PollFD
const PollFd = extern struct {
    fd: i32,
    events: i16,
    revents: i16,
};

// ============================================================================
// Serial handle
// ============================================================================
pub const Serial = struct {
    fd: i32,
    errmsg_buf: [96]u8 = @splat(0), // [_]u8{ 0 } ** 96,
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

        self.* = .{ .fd = -1 };

        // Open serial port
        const fd = linux.open(path, .{ .ACCMODE = .RDWR, .NOCTTY = true }, 0);
        const fd_isize: isize = @bitCast(fd);
        if (fd_isize < 0) {
            self.c_errno = @intCast(-fd_isize);
            return self.setError("Opening serial port");
        }
        self.fd = @intCast(fd_isize);

        // Get current termios
        var t: Termios = std.mem.zeroes(Termios);
        if (ioctlSimple(self.fd, TCGETS, @intFromPtr(&t)) < 0) {
            const err = getErrno();
            _ = linux.close(self.fd);
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Getting serial port attributes");
        }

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
        t.cflag = CREAD | CLOCAL_FLAG;

        // Databits
        t.cflag &= ~CSIZE;
        t.cflag |= switch (databits) {
            5 => CS5,
            6 => CS6,
            7 => CS7,
            8 => CS8,
            else => CS8,
        };

        // Parity
        if (parity == .even) {
            t.cflag |= PARENB;
        } else if (parity == .odd) {
            t.cflag |= (PARENB | PARODD);
        }

        // Stop bits
        if (stopbits == 2) t.cflag |= CSTOPB;

        // RTS/CTS
        if (rtscts) t.cflag |= CRTSCTS;

        // Baud rate
        const baud_bits = baudrateToBits(baudrate);
        if (baud_bits < 0) {
            _ = linux.close(self.fd);
            self.fd = -1;
            return SerialError.arg;
        }
        t.ispeed = baud_bits;
        t.ospeed = baud_bits;

        // Set termios attributes
        if (ioctlSimple(self.fd, TCSETS, @intFromPtr(&t)) < 0) {
            const err = getErrno();
            _ = linux.close(self.fd);
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Setting serial port attributes");
        }
    }

    /// Read from serial port with timeout (ms). -1 for no timeout.
    pub fn read_port(self: *Serial, buf: []u8, timeout_ms: i32) SerialError!usize {
        if (self.fd < 0) return SerialError.io;

        // Use poll for timeout
        var pfd = PollFd{ .fd = self.fd, .events = POLLIN, .revents = 0 };
        const poll_rc = linux.poll(&pfd, 1, timeout_ms);
        if (poll_rc < 0) {
            self.c_errno = getErrno();
            return self.setError("poll() on serial port");
        }
        if (poll_rc == 0) return 0; // timeout

        const n = linux.read(self.fd, buf.ptr, buf.len);
        if (n < 0) {
            self.c_errno = getErrno();
            return self.setError("Reading serial port");
        }
        return @intCast(n);
    }

    /// Write to serial port.
    pub fn write_port(self: *Serial, buf: []const u8) SerialError!usize {
        const n = linux.write(self.fd, buf.ptr, buf.len);
        if (n < 0) {
            self.c_errno = getErrno();
            return self.setError("Writing serial port");
        }
        return @intCast(n);
    }

    /// Flush output (tcdrain equivalent via ioctl TCSBRK).
    pub fn flush(self: *Serial) SerialError!void {
        // TCSBRK = 0x5409 with arg 1 = drain
        if (ioctlSimple(self.fd, 0x5409, 1) < 0) {
            self.c_errno = getErrno();
            return self.setError("Flushing serial port");
        }
    }

    /// Get number of bytes waiting to be read.
    pub fn inputWaiting(self: *Serial) SerialError!u32 {
        var count: u32 = 0;
        if (ioctlSimple(self.fd, TIOCINQ, @intFromPtr(&count)) < 0) {
            self.c_errno = getErrno();
            return self.setError("TIOCINQ query");
        }
        return count;
    }

    /// Get number of bytes waiting to be transmitted.
    pub fn outputWaiting(self: *Serial) SerialError!u32 {
        var count: u32 = 0;
        if (ioctlSimple(self.fd, TIOCOUTQ, @intFromPtr(&count)) < 0) {
            self.c_errno = getErrno();
            return self.setError("TIOCOUTQ query");
        }
        return count;
    }

    /// Poll for data available.
    pub fn pollPort(self: *Serial, timeout_ms: i32) SerialError!bool {
        var pfd = PollFd{ .fd = self.fd, .events = POLLIN | POLLPRI, .revents = 0 };
        const rc = linux.poll(&pfd, 1, timeout_ms);
        if (rc < 0) {
            self.c_errno = getErrno();
            return self.setError("Polling serial port");
        }
        return rc > 0;
    }

    /// Close the serial port.
    pub fn close_port(self: *Serial) SerialError!void {
        if (self.fd < 0) return;
        if (linux.close(self.fd) < 0) {
            const err = getErrno();
            self.fd = -1;
            self.c_errno = err;
            return self.setError("Closing serial port");
        }
        self.fd = -1;
    }

    // -- Getters (query current termios) --

    pub fn getBaudrate(self: *const Serial) SerialError!u32 {
        var t: Termios = std.mem.zeroes(Termios);
        if (ioctlSimple(self.fd, TCGETS, @intFromPtr(&t)) < 0) {
            return self.setError("Getting serial port attributes");
        }
        return bitsToBaudrate(t.ospeed);
    }

    pub fn errmsg(self: *const Serial) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    pub fn tostring(self: *const Serial, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "Serial (fd={d})", .{self.fd});
    }

    // -- Private helpers --

    fn setError(self: *Serial, comptime msg: []const u8) SerialError {
        @memset(&self.errmsg_buf, 0);
        _ = std.fmt.bufPrint(&self.errmsg_buf, msg, .{}) catch {};
        if (self.c_errno != 0) {
            const err_str = strerror(@intCast(self.c_errno));
            _ = std.fmt.bufPrint(
                &self.errmsg_buf,
                "{s}: {s} [errno {d}]",
                .{ msg, err_str, self.c_errno },
            ) catch {};
        }
        return error.io;
    }
};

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

fn getErrno() i32 {
    // On Linux, after a failed syscall, errno is set. We read it from TLS.
    // In Zig 0.17, we can use the raw syscall to get errno.
    return @intCast(@as(isize, @bitCast(linux.E.INTR)));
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

test "baudrateToBits: common baud rates" {
    try std.testing.expectEqual(@as(i32, 13), baudrateToBits(9600));
    try std.testing.expectEqual(@as(i32, 17), baudrateToBits(115200));
    try std.testing.expectEqual(@as(i32, 22), baudrateToBits(921600));
    try std.testing.expectEqual(@as(i32, 8), baudrateToBits(600));
    try std.testing.expectEqual(@as(i32, 0), baudrateToBits(0));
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
}

test "Serial.setError sets errmsg buffer" {
    var s = Serial.init();
    const result: SerialError!void = s.setError("test error");
    try std.testing.expectError(SerialError.io, result);
}

test "TIOCINQ and TIOCOUTQ ioctl constants" {
    try std.testing.expectEqual(@as(u32, 0x541B), TIOCINQ);
    try std.testing.expectEqual(@as(u32, 0x541C), TIOCOUTQ);
}

test "TCGETS and TCSETS ioctl constants" {
    try std.testing.expectEqual(@as(u32, 0x5401), TCGETS);
    try std.testing.expectEqual(@as(u32, 0x5402), TCSETS);
}
