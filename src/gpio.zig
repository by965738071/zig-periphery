//! Pure Zig GPIO implementation for Linux.
//!
//! Uses the character device interface (GPIO v2) via `/dev/gpiochipN`.
//! API mirrors the original C c-periphery GPIO module.

const std = @import("std");
const linux = std.os.linux;

// ============================================================================
// GPIO v2 ioctl magic (from linux/gpio.h)
// ============================================================================
const GPIO_MAGIC: u8 = 0xB4;

// Direction bits for _IOC
const _IOC_WRITE: u32 = 1;
const _IOC_READ: u32 = 2;

fn _IOR(comptime nr: u8, comptime size: u32) u32 {
    return (_IOC_READ << 30) | (size << 16) | (@as(u32, GPIO_MAGIC) << 8) | nr;
}

fn _IOWR(comptime nr: u8, comptime size: u32) u32 {
    return ((_IOC_READ | _IOC_WRITE) << 30) | (size << 16) | (@as(u32, GPIO_MAGIC) << 8) | nr;
}

// ============================================================================
// GPIO V2 structures (from linux/gpio.h)
// ============================================================================

const GPIOchipInfo = extern struct {
    name: [32]u8,
    label: [32]u8,
    lines: u32,
};

const GPIOv2LineAttribute = extern struct {
    id: u32,
    padding: u32,
    values_or_debounce: extern union {
        values: u64,
        debounce_period_us: u32,
    },
};

const GPIOv2LineConfigAttribute = extern struct {
    attr: GPIOv2LineAttribute,
    mask: u64,
};

const GPIOv2LineConfig = extern struct {
    flags: u64,
    attrs: [10]GPIOv2LineConfigAttribute,
    num_attrs: u32,
    padding: [5]u32,
};

const GPIOv2LineRequest = extern struct {
    offsets: [64]u32,
    consumer: [32]u8,
    config: GPIOv2LineConfig,
    num_lines: u32,
    padding: [5]u32,
};

const GPIOv2LineValues = extern struct {
    bits: u64,
    mask: u64,
};

const GPIOv2LineInfo = extern struct {
    offset: u32,
    flags: u32,
    name: [32]u8,
    consumer: [32]u8,
    num_attrs: u32,
    attrs: [10]GPIOv2LineAttribute,
    padding: [4]u32,
};

const GPIOv2LineEvent = extern struct {
    timestamp_ns: u64,
    id: u32,
    padding: u32,
};

// ============================================================================
// ioctl commands (computed at comptime from struct sizes)
// ============================================================================
const GPIO_GET_CHIPINFO_IOCTL: u32 = _IOR(0x01, @sizeOf(GPIOchipInfo));
const GPIO_V2_GET_LINEINFO_IOCTL: u32 = _IOWR(0x0A, @sizeOf(GPIOv2LineInfo));
const GPIO_V2_GET_LINE_IOCTL: u32 = _IOWR(0x0B, @sizeOf(GPIOv2LineRequest));
const GPIO_V2_LINE_GET_VALUES_IOCTL: u32 = _IOWR(0x0D, @sizeOf(GPIOv2LineValues));
const GPIO_V2_LINE_SET_VALUES_IOCTL: u32 = _IOWR(0x0E, @sizeOf(GPIOv2LineValues));

// ============================================================================
// GPIO V2 line flags (from linux/gpio.h)
// ============================================================================
const GPIO_V2_LINE_FLAG_INPUT: u64 = 1 << 0;
const GPIO_V2_LINE_FLAG_OUTPUT: u64 = 1 << 1;
const GPIO_V2_LINE_FLAG_ACTIVE_LOW: u64 = 1 << 2;
const GPIO_V2_LINE_FLAG_OPEN_DRAIN: u64 = 1 << 3;
const GPIO_V2_LINE_FLAG_OPEN_SOURCE: u64 = 1 << 4;
const GPIO_V2_LINE_FLAG_BIAS_PULL_UP: u64 = 1 << 5;
const GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN: u64 = 1 << 6;
const GPIO_V2_LINE_FLAG_BIAS_DISABLED: u64 = 1 << 7;
const GPIO_V2_LINE_FLAG_EDGE_RISING: u64 = 1 << 8;
const GPIO_V2_LINE_FLAG_EDGE_FALLING: u64 = 1 << 9;
const GPIO_V2_LINE_FLAG_EVENT_CLOCK_REALTIME: u64 = 1 << 10;
const GPIO_V2_LINE_FLAG_EVENT_CLOCK_MONOTONIC: u64 = 1 << 11;
const GPIO_V2_LINE_FLAG_EVENT_CLOCK_HTE: u64 = 1 << 12;

// Line attribute IDs
const GPIO_V2_LINE_ATTR_ID_DEBOUNCE: u32 = 1;
const GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES: u32 = 2;

// Line event IDs
const GPIO_V2_LINE_EVENT_RISING_EDGE: u32 = 1;
const GPIO_V2_LINE_EVENT_FALLING_EDGE: u32 = 2;

// ============================================================================
// Error set
// ============================================================================
pub const GpioError = error{
    arg,
    open,
    not_found,
    query,
    configure,
    unsupported,
    invalid_operation,
    io,
    close,
};

// ============================================================================
// Enums
// ============================================================================
pub const Direction = enum {
    in,
    out,
    out_low,
    out_high,
};

pub const Edge = enum {
    none,
    rising,
    falling,
    both,
};

pub const EventClock = enum {
    realtime,
    monotonic,
    hte,
};

pub const Bias = enum {
    default,
    pull_up,
    pull_down,
    disable,
};

pub const Drive = enum {
    default,
    open_drain,
    open_source,
};

// ============================================================================
// GPIO handle
// ============================================================================
pub const Gpio = struct {
    line_fd: i32,
    chip_fd: i32,
    line: u32,
    direction: Direction,
    edge: Edge,
    event_clock: EventClock,
    debounce_us: u32,
    bias: Bias,
    drive: Drive,
    inverted: bool,
    errmsg_buf: [96]u8 = @splat(0),// .{0},
    c_errno: i32 = 0,

    pub fn init() Gpio {
        return .{
            .line_fd = -1,
            .chip_fd = -1,
            .line = 0,
            .direction = .in,
            .edge = .none,
            .event_clock = .realtime,
            .debounce_us = 0,
            .bias = .default,
            .drive = .default,
            .inverted = false,
        };
    }

    /// Open a GPIO line with simple configuration.
    pub fn open(self: *Gpio, chip_path: [*:0]const u8, line: u32, direction: Direction) GpioError!void {
        return self.openAdvanced(chip_path, line, .{
            .direction = direction,
            .edge = .none,
            .event_clock = .realtime,
            .debounce_us = 0,
            .bias = .default,
            .drive = .default,
            .inverted = false,
            .label = "periphery",
        });
    }

    pub const Config = struct {
        direction: Direction = .in,
        edge: Edge = .none,
        event_clock: EventClock = .realtime,
        debounce_us: u32 = 0,
        bias: Bias = .default,
        drive: Drive = .default,
        inverted: bool = false,
        label: [*:0]const u8 = "periphery",
    };

    /// Open a GPIO line with advanced configuration.
    pub fn openAdvanced(self: *Gpio, chip_path: [*:0]const u8, line: u32, config: Config) GpioError!void {
        self.close() catch {};

        self.line = line;
        self.direction = config.direction;
        self.edge = config.edge;
        self.event_clock = config.event_clock;
        self.debounce_us = config.debounce_us;
        self.bias = config.bias;
        self.drive = config.drive;
        self.inverted = config.inverted;

        // Open chip device
        const chip_fd = linux.open(chip_path, .{ .ACCMODE = .RDWR }, 0);
        const chip_isize: isize = @bitCast(chip_fd);
        if (chip_isize < 0) {
            self.c_errno = @intCast(-chip_isize);
            return self.setError("Opening GPIO chip");
        }
        self.chip_fd = @intCast(chip_isize);

        // Request line via GPIO v2
        self.reopen(config) catch |err| {
            _ = linux.close(self.chip_fd);
            self.chip_fd = -1;
            return err;
        };
    }

    /// Read the GPIO line value.
    pub fn read(self: *Gpio) GpioError!bool {
        var values = GPIOv2LineValues{ .bits = 0, .mask = 1 };

        if (ioctlSimple(self.line_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, @intFromPtr(&values)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Getting line value");
        }

        return (values.bits & 1) != 0;
    }

    /// Write a value to the GPIO line.
    pub fn write(self: *Gpio, value: bool) GpioError!void {
        if (self.direction != .out and self.direction != .out_low and self.direction != .out_high)
            return self.setError("Invalid operation: cannot write to input GPIO");

        var values = GPIOv2LineValues{ .bits = if (value) 1 else 0, .mask = 1 };

        if (ioctlSimple(self.line_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, @intFromPtr(&values)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Setting line value");
        }
    }

    /// Read an event from the GPIO line (for interrupt-capable inputs).
    pub fn readEvent(self: *Gpio) GpioError!struct { edge: Edge, timestamp_ns: u64 } {
        if (self.direction != .in)
            return self.setError("Invalid operation: cannot read event of output GPIO");
        if (self.edge == .none)
            return self.setError("Invalid operation: GPIO edge not set");

        var event: GPIOv2LineEvent = std.mem.zeroes(GPIOv2LineEvent);
        const n = linux.read(self.line_fd, @ptrCast(&event), @sizeOf(GPIOv2LineEvent));
        const n_isize: isize = @bitCast(n);
        if (n_isize < @as(isize, @intCast(@sizeOf(GPIOv2LineEvent)))) {
            self.c_errno = getErrno();
            return self.setError("Reading GPIO event");
        }

        return .{
            .edge = if (event.id == GPIO_V2_LINE_EVENT_RISING_EDGE)
                .rising
            else if (event.id == GPIO_V2_LINE_EVENT_FALLING_EDGE)
                .falling
            else
                .none,
            .timestamp_ns = event.timestamp_ns,
        };
    }

    /// Poll the GPIO line for events.
    pub fn poll(self: *Gpio, timeout_ms: i32) GpioError!bool {
        if (self.direction != .in)
            return self.setError("Invalid operation: cannot poll output GPIO");

        var pfd = linux.pollfd{ .fd = self.line_fd, .events = linux.POLL.IN | linux.POLL.PRI | linux.POLL.ERR, .revents = 0 };
        const rc = linux.poll(&pfd, 1, timeout_ms);
        if (rc < 0) {
            self.c_errno = getErrno();
            return self.setError("Polling GPIO line");
        }
        return rc > 0;
    }

    /// Close the GPIO line and chip.
    pub fn close(self: *Gpio) GpioError!void {
        if (self.line_fd >= 0) {
            if (linux.close(self.line_fd) < 0) {
                const err = getErrno();
                self.line_fd = -1;
                self.c_errno = err;
                return self.setError("Closing GPIO line");
            }
            self.line_fd = -1;
        }
        if (self.chip_fd >= 0) {
            if (linux.close(self.chip_fd) < 0) {
                const err = getErrno();
                self.chip_fd = -1;
                self.c_errno = err;
                return self.setError("Closing GPIO chip");
            }
            self.chip_fd = -1;
        }
    }

    // -- Getters --

    pub fn getLine(self: *const Gpio) u32 {
        return self.line;
    }

    pub fn getDirection(self: *const Gpio) Direction {
        return self.direction;
    }

    pub fn getEdge(self: *const Gpio) Edge {
        return self.edge;
    }

    pub fn getInverted(self: *const Gpio) bool {
        return self.inverted;
    }

    pub fn getFd(self: *const Gpio) i32 {
        return self.line_fd;
    }

    pub fn getChipFd(self: *const Gpio) i32 {
        return self.chip_fd;
    }

    pub fn getName(self: *const Gpio) GpioError![32]u8 {
        var info: GPIOv2LineInfo = std.mem.zeroes(GPIOv2LineInfo);
        info.offset = self.line;
        if (ioctlSimple(self.chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, @intFromPtr(&info)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Querying GPIO line info");
        }
        return info.name;
    }

    pub fn getLabel(self: *const Gpio) GpioError![32]u8 {
        var info: GPIOv2LineInfo = std.mem.zeroes(GPIOv2LineInfo);
        info.offset = self.line;
        if (ioctlSimple(self.chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, @intFromPtr(&info)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Querying GPIO line info");
        }
        return info.consumer;
    }

    pub fn getChipName(self: *const Gpio) GpioError![32]u8 {
        var chip_info: GPIOchipInfo = std.mem.zeroes(GPIOchipInfo);
        if (ioctlSimple(self.chip_fd, GPIO_GET_CHIPINFO_IOCTL, @intFromPtr(&chip_info)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Querying GPIO chip info");
        }
        return chip_info.name;
    }

    pub fn getChipLabel(self: *const Gpio) GpioError![32]u8 {
        var chip_info: GPIOchipInfo = std.mem.zeroes(GPIOchipInfo);
        if (ioctlSimple(self.chip_fd, GPIO_GET_CHIPINFO_IOCTL, @intFromPtr(&chip_info)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Querying GPIO chip info");
        }
        return chip_info.label;
    }

    // -- Setters (reopen with new config) --

    pub fn setDirection(self: *Gpio, direction: Direction) GpioError!void {
        if (self.direction == direction) return;
        return self.reopen(.{
            .direction = direction,
            .edge = .none,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = "periphery",
        });
    }

    pub fn setEdge(self: *Gpio, edge: Edge) GpioError!void {
        if (self.direction != .in)
            return self.setError("Invalid operation: cannot set edge on output GPIO");
        if (self.edge == edge) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = "periphery",
        });
    }

    pub fn setInverted(self: *Gpio, inverted: bool) GpioError!void {
        if (self.inverted == inverted) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = inverted,
            .label = "periphery",
        });
    }

    pub fn setBias(self: *Gpio, bias: Bias) GpioError!void {
        if (self.bias == bias) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = "periphery",
        });
    }

    pub fn setDrive(self: *Gpio, drive: Drive) GpioError!void {
        if (self.direction != .out and drive != .default)
            return self.setError("Invalid operation: cannot set line drive on input GPIO");
        if (self.drive == drive) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = drive,
            .inverted = self.inverted,
            .label = "periphery",
        });
    }

    pub fn setDebounceUs(self: *Gpio, debounce_us: u32) GpioError!void {
        if (self.direction != .in)
            return self.setError("Invalid operation: cannot set debounce on output GPIO");
        if (self.debounce_us == debounce_us) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = "periphery",
        });
    }

    pub fn errmsg(self: *const Gpio) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    pub fn tostring(self: *const Gpio, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "GPIO (line={d}, fd={d})", .{ self.line, self.line_fd });
    }

    // -- Private helpers --

    fn reopen(self: *Gpio, config: Config) GpioError!void {
        var flags: u64 = 0;

        // Direction flags
        if (config.direction == .in) {
            flags |= GPIO_V2_LINE_FLAG_INPUT;
            // Edge flags for input
            flags |= switch (config.edge) {
                .rising => GPIO_V2_LINE_FLAG_EDGE_RISING,
                .falling => GPIO_V2_LINE_FLAG_EDGE_FALLING,
                .both => GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING,
                .none => 0,
            };
            // Event clock for input with edge
            if (config.edge != .none) {
                flags |= switch (config.event_clock) {
                    .realtime => GPIO_V2_LINE_FLAG_EVENT_CLOCK_REALTIME,
                    .monotonic => GPIO_V2_LINE_FLAG_EVENT_CLOCK_MONOTONIC,
                    .hte => GPIO_V2_LINE_FLAG_EVENT_CLOCK_HTE,
                };
            }
        } else {
            flags |= GPIO_V2_LINE_FLAG_OUTPUT;
        }

        // Bias flags
        flags |= switch (config.bias) {
            .pull_up => GPIO_V2_LINE_FLAG_BIAS_PULL_UP,
            .pull_down => GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN,
            .disable => GPIO_V2_LINE_FLAG_BIAS_DISABLED,
            .default => 0,
        };

        // Drive flags
        flags |= switch (config.drive) {
            .open_drain => GPIO_V2_LINE_FLAG_OPEN_DRAIN,
            .open_source => GPIO_V2_LINE_FLAG_OPEN_SOURCE,
            .default => 0,
        };

        // Active low
        if (config.inverted) flags |= GPIO_V2_LINE_FLAG_ACTIVE_LOW;

        // Close existing line fd if any
        if (self.line_fd >= 0) {
            _ = linux.close(self.line_fd);
            self.line_fd = -1;
        }

        // Build line request
        var request: GPIOv2LineRequest = std.mem.zeroes(GPIOv2LineRequest);
        request.offsets[0] = self.line;
        @memcpy(request.consumer[0..@min(config.label.len, 31)], config.label[0..@min(config.label.len, 31)]);
        request.config.flags = flags;
        request.num_lines = 1;

        // For output with initial value
        if (config.direction != .in) {
            const initial_value = (config.direction == .out_high);
            request.config.num_attrs = 1;
            request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
            request.config.attrs[0].attr.values_or_debounce.values = @intFromBool(initial_value);
            request.config.attrs[0].mask = 1;
        }

        // For input with debounce
        if (config.direction == .in and config.debounce_us > 0) {
            request.config.num_attrs = 1;
            request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_DEBOUNCE;
            request.config.attrs[0].attr.values_or_debounce.debounce_period_us = config.debounce_us;
            request.config.attrs[0].mask = 1;
        }

        if (ioctlSimple(self.chip_fd, GPIO_V2_GET_LINE_IOCTL, @intFromPtr(&request)) < 0) {
            self.c_errno = getErrno();
            return self.setError("Opening GPIO line handle");
        }

        self.line_fd = request.fd;
    }

    fn setError(self: *Gpio, comptime msg: []const u8) GpioError {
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
// Helpers
// ============================================================================

fn ioctlSimple(fd: i32, request: u32, arg: usize) isize {
    return @bitCast(linux.ioctl(fd, request, arg));
}

fn getErrno() i32 {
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

test "GPIO v2 ioctl constants" {
    // Magic number
    try std.testing.expectEqual(@as(u8, 0xB4), GPIO_MAGIC);

    // ioctl direction bits
    const chip_dir = (GPIO_GET_CHIPINFO_IOCTL >> 30) & 0x3;
    try std.testing.expectEqual(@as(u32, _IOC_READ), chip_dir);

    const line_dir = (GPIO_V2_GET_LINE_IOCTL >> 30) & 0x3;
    try std.testing.expectEqual(@as(u32, _IOC_READ | _IOC_WRITE), line_dir);

    const vals_dir = (GPIO_V2_LINE_SET_VALUES_IOCTL >> 30) & 0x3;
    try std.testing.expectEqual(@as(u32, _IOC_READ | _IOC_WRITE), vals_dir);
}

test "GPIOv2LineValues layout" {
    try std.testing.expectEqual(@as(usize, 16), @sizeOf(GPIOv2LineValues));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineValues, "bits"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(GPIOv2LineValues, "mask"));
}

test "GPIOv2LineRequest layout" {
    // offsets(64*4=256) + consumer(32) + config(...) + num_lines(4) + padding(20)
    try std.testing.expect(@sizeOf(GPIOv2LineRequest) > 256);
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineRequest, "offsets"));
    try std.testing.expectEqual(@as(usize, 256), @offsetOf(GPIOv2LineRequest, "consumer"));
}

test "GPIOv2LineEvent layout" {
    try std.testing.expectEqual(@as(usize, 16), @sizeOf(GPIOv2LineEvent));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineEvent, "timestamp_ns"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(GPIOv2LineEvent, "id"));
}

test "GPIO line flags" {
    try std.testing.expect(GPIO_V2_LINE_FLAG_INPUT != GPIO_V2_LINE_FLAG_OUTPUT);
    try std.testing.expect(GPIO_V2_LINE_FLAG_ACTIVE_LOW != 0);
    try std.testing.expect(GPIO_V2_LINE_FLAG_OPEN_DRAIN != GPIO_V2_LINE_FLAG_OPEN_SOURCE);
    try std.testing.expect(GPIO_V2_LINE_FLAG_BIAS_PULL_UP != GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN);
    try std.testing.expect(GPIO_V2_LINE_FLAG_EDGE_RISING != GPIO_V2_LINE_FLAG_EDGE_FALLING);
}

test "Gpio.init() creates default state" {
    const g = Gpio.init();
    try std.testing.expectEqual(@as(i32, -1), g.line_fd);
    try std.testing.expectEqual(@as(i32, -1), g.chip_fd);
    try std.testing.expectEqual(Direction.in, g.direction);
    try std.testing.expectEqual(Edge.none, g.edge);
    try std.testing.expectEqual(Bias.default, g.bias);
    try std.testing.expectEqual(Drive.default, g.drive);
    try std.testing.expectEqual(false, g.inverted);
}

test "GPIO line event IDs" {
    try std.testing.expectEqual(@as(u32, 1), GPIO_V2_LINE_EVENT_RISING_EDGE);
    try std.testing.expectEqual(@as(u32, 2), GPIO_V2_LINE_EVENT_FALLING_EDGE);
    try std.testing.expect(GPIO_V2_LINE_EVENT_RISING_EDGE != GPIO_V2_LINE_EVENT_FALLING_EDGE);
}

test "GPIO line attribute IDs" {
    try std.testing.expectEqual(@as(u32, 1), GPIO_V2_LINE_ATTR_ID_DEBOUNCE);
    try std.testing.expectEqual(@as(u32, 2), GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES);
}
