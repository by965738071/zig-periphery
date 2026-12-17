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

// NOTE: field order and sizes must match the kernel UAPI exactly, because
// @sizeOf() is baked into the ioctl request numbers below.
const GPIOchipInfo = extern struct {
    name: [32]u8,
    label: [32]u8,
    lines: u32,
};

const GPIOv2LineAttribute = extern struct {
    id: u32,
    padding: u32,
    values_or_debounce: extern union {
        flags: u64,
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
    num_attrs: u32,
    padding: [5]u32,
    attrs: [10]GPIOv2LineConfigAttribute,
};

const GPIOv2LineRequest = extern struct {
    offsets: [64]u32,
    consumer: [32]u8,
    config: GPIOv2LineConfig,
    num_lines: u32,
    event_buffer_size: u32,
    padding: [5]u32,
    fd: i32,
};

const GPIOv2LineValues = extern struct {
    bits: u64,
    mask: u64,
};

const GPIOv2LineInfo = extern struct {
    name: [32]u8,
    consumer: [32]u8,
    offset: u32,
    num_attrs: u32,
    flags: u64,
    attrs: [10]GPIOv2LineAttribute,
    padding: [4]u32,
};

const GPIOv2LineEvent = extern struct {
    timestamp_ns: u64,
    id: u32,
    offset: u32,
    seqno: u32,
    line_seqno: u32,
    padding: [6]u32,
};

// ============================================================================
// ioctl commands (computed at comptime from struct sizes)
// ============================================================================
const GPIO_GET_CHIPINFO_IOCTL: u32 = _IOR(0x01, @sizeOf(GPIOchipInfo));
const GPIO_V2_GET_LINEINFO_IOCTL: u32 = _IOWR(0x05, @sizeOf(GPIOv2LineInfo));
const GPIO_V2_GET_LINE_IOCTL: u32 = _IOWR(0x07, @sizeOf(GPIOv2LineRequest));
const GPIO_V2_LINE_GET_VALUES_IOCTL: u32 = _IOWR(0x0E, @sizeOf(GPIOv2LineValues));
const GPIO_V2_LINE_SET_VALUES_IOCTL: u32 = _IOWR(0x0F, @sizeOf(GPIOv2LineValues));

// ============================================================================
// GPIO V2 line flags (from linux/gpio.h, enum gpio_v2_line_flag)
// ============================================================================
const GPIO_V2_LINE_FLAG_USED: u64 = 1 << 0;
const GPIO_V2_LINE_FLAG_ACTIVE_LOW: u64 = 1 << 1;
const GPIO_V2_LINE_FLAG_INPUT: u64 = 1 << 2;
const GPIO_V2_LINE_FLAG_OUTPUT: u64 = 1 << 3;
const GPIO_V2_LINE_FLAG_EDGE_RISING: u64 = 1 << 4;
const GPIO_V2_LINE_FLAG_EDGE_FALLING: u64 = 1 << 5;
const GPIO_V2_LINE_FLAG_OPEN_DRAIN: u64 = 1 << 6;
const GPIO_V2_LINE_FLAG_OPEN_SOURCE: u64 = 1 << 7;
const GPIO_V2_LINE_FLAG_BIAS_PULL_UP: u64 = 1 << 8;
const GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN: u64 = 1 << 9;
const GPIO_V2_LINE_FLAG_BIAS_DISABLED: u64 = 1 << 10;
const GPIO_V2_LINE_FLAG_EVENT_CLOCK_REALTIME: u64 = 1 << 11;
const GPIO_V2_LINE_FLAG_EVENT_CLOCK_HTE: u64 = 1 << 12;

// Line attribute IDs (enum gpio_v2_line_attr_id)
const GPIO_V2_LINE_ATTR_ID_FLAGS: u32 = 1;
const GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES: u32 = 2;
const GPIO_V2_LINE_ATTR_ID_DEBOUNCE: u32 = 3;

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
    // Keep the consumer label so setters can re-request the line without
    // silently replacing the caller's label with the default one.
    label_buf: [32:0]u8 = blk: {
        var buf: [32:0]u8 = @splat(0);
        @memcpy(buf[0.."periphery".len], "periphery");
        break :blk buf;
    },
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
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
        // A failed close() leaves an errno behind that must not leak into
        // the message of the next failure.
        self.c_errno = 0;

        self.line = line;
        self.direction = config.direction;
        self.edge = config.edge;
        self.event_clock = config.event_clock;
        self.debounce_us = config.debounce_us;
        self.bias = config.bias;
        self.drive = config.drive;
        self.inverted = config.inverted;
        const label_len = @min(std.mem.len(config.label), self.label_buf.len - 1);
        @memcpy(self.label_buf[0..label_len], config.label[0..label_len]);
        self.label_buf[label_len] = 0;

        // Open chip device
        const chip_rc = linux.open(chip_path, .{ .ACCMODE = .RDWR }, 0);
        if (linux.errno(chip_rc) != .SUCCESS) {
            self.c_errno = errnoOf(chip_rc);
            return self.setError("Opening GPIO chip", error.open);
        }
        self.chip_fd = @intCast(chip_rc);

        // Request line via GPIO v2
        self.reopen(config, error.open) catch |err| {
            _ = linux.close(self.chip_fd);
            self.chip_fd = -1;
            return err;
        };
    }

    /// Read the GPIO line value.
    pub fn read(self: *Gpio) GpioError!bool {
        try self.checkLine();
        var values = GPIOv2LineValues{ .bits = 0, .mask = 1 };

        const rc = ioctlSimple(self.line_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, @intFromPtr(&values));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Getting line value", error.io);
        }

        return (values.bits & 1) != 0;
    }

    /// Write a value to the GPIO line.
    pub fn write(self: *Gpio, value: bool) GpioError!void {
        try self.checkLine();
        if (self.direction != .out and self.direction != .out_low and self.direction != .out_high) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot write to input GPIO", error.invalid_operation);
        }

        var values = GPIOv2LineValues{ .bits = if (value) 1 else 0, .mask = 1 };

        const rc = ioctlSimple(self.line_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, @intFromPtr(&values));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Setting line value", error.io);
        }
    }

    /// Read an event from the GPIO line (for interrupt-capable inputs).
    pub fn readEvent(self: *Gpio) GpioError!struct { edge: Edge, timestamp_ns: u64 } {
        try self.checkLine();
        if (self.direction != .in) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot read event of output GPIO", error.invalid_operation);
        }
        if (self.edge == .none) {
            self.c_errno = 0;
            return self.setError("Invalid operation: GPIO edge not set", error.invalid_operation);
        }

        var event: GPIOv2LineEvent = std.mem.zeroes(GPIOv2LineEvent);
        const n = linux.read(self.line_fd, @ptrCast(&event), @sizeOf(GPIOv2LineEvent));
        if (linux.errno(n) != .SUCCESS) {
            self.c_errno = errnoOf(n);
            return self.setError("Reading GPIO event", error.io);
        }
        // A whole event is 48 bytes, anything less means the read was cut short.
        if (n < @sizeOf(GPIOv2LineEvent)) {
            self.c_errno = 0;
            return self.setError("Reading GPIO event: short read", error.io);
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
        try self.checkLine();
        if (self.direction != .in) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot poll output GPIO", error.invalid_operation);
        }

        var pfd = linux.pollfd{ .fd = self.line_fd, .events = linux.POLL.IN | linux.POLL.PRI | linux.POLL.ERR, .revents = 0 };
        const rc = linux.poll(@ptrCast(&pfd), 1, timeout_ms);
        if (linux.errno(rc) != .SUCCESS) {
            self.c_errno = errnoOf(rc);
            return self.setError("Polling GPIO line", error.io);
        }
        if (rc == 0) return false; // timed out
        // Poll reported something, but not an event we asked for: the line
        // (or the whole chip) went away.
        if (pfd.revents & (linux.POLL.ERR | linux.POLL.HUP | linux.POLL.NVAL) != 0) {
            self.c_errno = 0;
            return self.setError("GPIO line hung up", error.io);
        }
        return pfd.revents & (linux.POLL.IN | linux.POLL.PRI) != 0;
    }

    /// Close the GPIO line and chip.
    pub fn close(self: *Gpio) GpioError!void {
        var first_err: ?i32 = null;
        var first_msg: []const u8 = "";
        if (self.line_fd >= 0) {
            const fd = self.line_fd;
            self.line_fd = -1;
            const rc = linux.close(fd);
            if (linux.errno(rc) != .SUCCESS) {
                first_err = errnoOf(rc);
                first_msg = "Closing GPIO line";
            }
        }
        if (self.chip_fd >= 0) {
            const fd = self.chip_fd;
            self.chip_fd = -1;
            const rc = linux.close(fd);
            if (linux.errno(rc) != .SUCCESS and first_err == null) {
                first_err = errnoOf(rc);
                first_msg = "Closing GPIO chip";
            }
        }
        if (first_err) |err| {
            self.c_errno = err;
            return self.setError(first_msg, error.close);
        }
        self.c_errno = 0;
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

    pub fn getName(self: *Gpio) GpioError![32]u8 {
        try self.checkChip();
        var info: GPIOv2LineInfo = std.mem.zeroes(GPIOv2LineInfo);
        info.offset = self.line;
        const rc = ioctlSimple(self.chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, @intFromPtr(&info));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Querying GPIO line info", error.query);
        }
        return info.name;
    }

    pub fn getLabel(self: *Gpio) GpioError![32]u8 {
        try self.checkChip();
        var info: GPIOv2LineInfo = std.mem.zeroes(GPIOv2LineInfo);
        info.offset = self.line;
        const rc = ioctlSimple(self.chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, @intFromPtr(&info));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Querying GPIO line info", error.query);
        }
        return info.consumer;
    }

    pub fn getChipName(self: *Gpio) GpioError![32]u8 {
        try self.checkChip();
        var chip_info: GPIOchipInfo = std.mem.zeroes(GPIOchipInfo);
        const rc = ioctlSimple(self.chip_fd, GPIO_GET_CHIPINFO_IOCTL, @intFromPtr(&chip_info));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Querying GPIO chip info", error.query);
        }
        return chip_info.name;
    }

    pub fn getChipLabel(self: *Gpio) GpioError![32]u8 {
        try self.checkChip();
        var chip_info: GPIOchipInfo = std.mem.zeroes(GPIOchipInfo);
        const rc = ioctlSimple(self.chip_fd, GPIO_GET_CHIPINFO_IOCTL, @intFromPtr(&chip_info));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Querying GPIO chip info", error.query);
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
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
    }

    pub fn setEdge(self: *Gpio, edge: Edge) GpioError!void {
        if (self.direction != .in) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot set edge on output GPIO", error.invalid_operation);
        }
        if (self.edge == edge) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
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
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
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
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
    }

    pub fn setDrive(self: *Gpio, drive: Drive) GpioError!void {
        if (self.direction != .out and drive != .default) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot set line drive on input GPIO", error.invalid_operation);
        }
        if (self.drive == drive) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = self.debounce_us,
            .bias = self.bias,
            .drive = drive,
            .inverted = self.inverted,
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
    }

    pub fn setDebounceUs(self: *Gpio, debounce_us: u32) GpioError!void {
        if (self.direction != .in) {
            self.c_errno = 0;
            return self.setError("Invalid operation: cannot set debounce on output GPIO", error.invalid_operation);
        }
        if (self.debounce_us == debounce_us) return;
        return self.reopen(.{
            .direction = self.direction,
            .edge = self.edge,
            .event_clock = self.event_clock,
            .debounce_us = debounce_us,
            .bias = self.bias,
            .drive = self.drive,
            .inverted = self.inverted,
            .label = @ptrCast(&self.label_buf),
        }, error.configure);
    }

    pub fn errmsg(self: *const Gpio) [:0]const u8 {
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn tostring(self: *const Gpio, buf: []u8) ![]u8 {
        return std.fmt.bufPrint(buf, "GPIO (line={d}, fd={d})", .{ self.line, self.line_fd });
    }

    // -- Private helpers --

    /// Guard for operations that need an already-requested line.
    fn checkLine(self: *Gpio) GpioError!void {
        self.c_errno = 0;
        if (self.line_fd < 0)
            return self.setError("Invalid operation: GPIO line not open", error.invalid_operation);
    }

    /// Guard for operations that need the chip device (line info queries).
    fn checkChip(self: *Gpio) GpioError!void {
        self.c_errno = 0;
        if (self.chip_fd < 0)
            return self.setError("Invalid operation: GPIO chip not open", error.invalid_operation);
    }

    /// (Re-)request the line with `config`. `err` selects the error variant
    /// reported for a failed request: `error.open` during open(),
    /// `error.configure` from the setters.
    fn reopen(self: *Gpio, config: Config, err: GpioError) GpioError!void {
        if (self.chip_fd < 0) {
            self.c_errno = 0;
            return self.setError("Invalid operation: GPIO chip not open", error.open);
        }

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
            // Event clock for input with edge. There is no MONOTONIC flag:
            // monotonic is the kernel default when neither flag is set.
            if (config.edge != .none) {
                flags |= switch (config.event_clock) {
                    .realtime => GPIO_V2_LINE_FLAG_EVENT_CLOCK_REALTIME,
                    .monotonic => 0,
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
        // config.label is a many-item sentinel pointer: it has no `.len`.
        const label_len = @min(std.mem.len(config.label), request.consumer.len - 1);
        @memcpy(request.consumer[0..label_len], config.label[0..label_len]);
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

        const rc = ioctlSimple(self.chip_fd, GPIO_V2_GET_LINE_IOCTL, @intFromPtr(&request));
        if (rc < 0) {
            self.c_errno = errnoOf(rc);
            return self.setError("Opening GPIO line handle", err);
        }

        self.line_fd = request.fd;

        // The kernel accepted the new configuration: keep the cached state in
        // sync with the hardware. Without this, getters and the direction/
        // edge guards in write()/readEvent() would keep reporting the old
        // configuration after a setter call.
        self.syncConfig(config);
    }

    /// Update cached configuration after the kernel accepted a (re)request.
    /// Kept separate so the state-update logic can be tested without hardware.
    fn syncConfig(self: *Gpio, config: Config) void {
        self.direction = config.direction;
        self.edge = config.edge;
        self.event_clock = config.event_clock;
        self.debounce_us = config.debounce_us;
        self.bias = config.bias;
        self.drive = config.drive;
        self.inverted = config.inverted;
    }

    fn setError(self: *Gpio, msg: []const u8, err: GpioError) GpioError {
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
    // offsets(64*4=256) + consumer(32) + config(272) + num_lines(4)
    // + event_buffer_size(4) + padding[5](20) + fd(4)
    try std.testing.expectEqual(@as(usize, 592), @sizeOf(GPIOv2LineRequest));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineRequest, "offsets"));
    try std.testing.expectEqual(@as(usize, 256), @offsetOf(GPIOv2LineRequest, "consumer"));
    try std.testing.expectEqual(@as(usize, 288), @offsetOf(GPIOv2LineRequest, "config"));
    try std.testing.expectEqual(@as(usize, 560), @offsetOf(GPIOv2LineRequest, "num_lines"));
    try std.testing.expectEqual(@as(usize, 564), @offsetOf(GPIOv2LineRequest, "event_buffer_size"));
    try std.testing.expectEqual(@as(usize, 588), @offsetOf(GPIOv2LineRequest, "fd"));
}

test "GPIOv2LineEvent layout" {
    // timestamp_ns(8) + id/offset/seqno/line_seqno(16) + padding[6](24)
    try std.testing.expectEqual(@as(usize, 48), @sizeOf(GPIOv2LineEvent));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineEvent, "timestamp_ns"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(GPIOv2LineEvent, "id"));
    try std.testing.expectEqual(@as(usize, 12), @offsetOf(GPIOv2LineEvent, "offset"));
    try std.testing.expectEqual(@as(usize, 16), @offsetOf(GPIOv2LineEvent, "seqno"));
    try std.testing.expectEqual(@as(usize, 20), @offsetOf(GPIOv2LineEvent, "line_seqno"));
}

test "GPIOv2LineConfig layout" {
    // flags(8) + num_attrs(4) + padding[5](20) + attrs[10]*24(240)
    try std.testing.expectEqual(@as(usize, 272), @sizeOf(GPIOv2LineConfig));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineConfig, "flags"));
    try std.testing.expectEqual(@as(usize, 8), @offsetOf(GPIOv2LineConfig, "num_attrs"));
    try std.testing.expectEqual(@as(usize, 32), @offsetOf(GPIOv2LineConfig, "attrs"));
}

test "GPIOv2LineInfo layout" {
    // name(32) + consumer(32) + offset(4) + num_attrs(4) + flags(8)
    // + attrs[10]*16(160) + padding[4](16)
    try std.testing.expectEqual(@as(usize, 256), @sizeOf(GPIOv2LineInfo));
    try std.testing.expectEqual(@as(usize, 0), @offsetOf(GPIOv2LineInfo, "name"));
    try std.testing.expectEqual(@as(usize, 32), @offsetOf(GPIOv2LineInfo, "consumer"));
    try std.testing.expectEqual(@as(usize, 64), @offsetOf(GPIOv2LineInfo, "offset"));
    try std.testing.expectEqual(@as(usize, 72), @offsetOf(GPIOv2LineInfo, "flags"));
}

test "GPIO ioctl numbers match the kernel UAPI" {
    // _IOWR/_IOR encode direction | size | magic 0xB4 | nr
    const nr = struct {
        fn get(cmd: u32) u8 {
            return @truncate(cmd & 0xff);
        }
        fn dir(cmd: u32) u32 {
            return (cmd >> 30) & 0x3;
        }
    };
    try std.testing.expectEqual(@as(u8, 0x01), nr.get(GPIO_GET_CHIPINFO_IOCTL));
    try std.testing.expectEqual(@as(u8, 0x05), nr.get(GPIO_V2_GET_LINEINFO_IOCTL));
    try std.testing.expectEqual(@as(u8, 0x07), nr.get(GPIO_V2_GET_LINE_IOCTL));
    try std.testing.expectEqual(@as(u8, 0x0E), nr.get(GPIO_V2_LINE_GET_VALUES_IOCTL));
    try std.testing.expectEqual(@as(u8, 0x0F), nr.get(GPIO_V2_LINE_SET_VALUES_IOCTL));
    try std.testing.expectEqual(@as(u32, 2), nr.dir(GPIO_GET_CHIPINFO_IOCTL));
    try std.testing.expectEqual(@as(u32, 3), nr.dir(GPIO_V2_GET_LINE_IOCTL));
    // size field must carry the real struct size
    try std.testing.expectEqual(@sizeOf(GPIOv2LineRequest), (GPIO_V2_GET_LINE_IOCTL >> 16) & 0x3FFF);
    try std.testing.expectEqual(@sizeOf(GPIOv2LineInfo), (GPIO_V2_GET_LINEINFO_IOCTL >> 16) & 0x3FFF);
}

test "GPIO line flags" {
    try std.testing.expect(GPIO_V2_LINE_FLAG_INPUT != GPIO_V2_LINE_FLAG_OUTPUT);
    try std.testing.expect(GPIO_V2_LINE_FLAG_ACTIVE_LOW != 0);
    try std.testing.expect(GPIO_V2_LINE_FLAG_OPEN_DRAIN != GPIO_V2_LINE_FLAG_OPEN_SOURCE);
    try std.testing.expect(GPIO_V2_LINE_FLAG_BIAS_PULL_UP != GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN);
    try std.testing.expect(GPIO_V2_LINE_FLAG_EDGE_RISING != GPIO_V2_LINE_FLAG_EDGE_FALLING);
    // Values from enum gpio_v2_line_flag
    try std.testing.expectEqual(@as(u64, 1 << 2), GPIO_V2_LINE_FLAG_INPUT);
    try std.testing.expectEqual(@as(u64, 1 << 3), GPIO_V2_LINE_FLAG_OUTPUT);
    try std.testing.expectEqual(@as(u64, 1 << 1), GPIO_V2_LINE_FLAG_ACTIVE_LOW);
    try std.testing.expectEqual(@as(u64, 1 << 8), GPIO_V2_LINE_FLAG_BIAS_PULL_UP);
    try std.testing.expectEqual(@as(u64, 1 << 11), GPIO_V2_LINE_FLAG_EVENT_CLOCK_REALTIME);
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
    try std.testing.expectEqual(@as(u32, 1), GPIO_V2_LINE_ATTR_ID_FLAGS);
    try std.testing.expectEqual(@as(u32, 2), GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES);
    try std.testing.expectEqual(@as(u32, 3), GPIO_V2_LINE_ATTR_ID_DEBOUNCE);
}

test "reopened configuration is reflected in cached state" {
    var g = Gpio.init();
    g.syncConfig(.{
        .direction = .out_high,
        .edge = .both,
        .event_clock = .realtime,
        .debounce_us = 1000,
        .bias = .pull_up,
        .drive = .open_drain,
        .inverted = true,
    });
    try std.testing.expectEqual(Direction.out_high, g.getDirection());
    try std.testing.expectEqual(Edge.both, g.getEdge());
    try std.testing.expectEqual(@as(u32, 1000), g.debounce_us);
    try std.testing.expectEqual(Bias.pull_up, g.bias);
    try std.testing.expectEqual(Drive.open_drain, g.drive);
    try std.testing.expect(g.getInverted());
    try std.testing.expectEqual(EventClock.realtime, g.event_clock);
}

test "setter keeps the caller's consumer label" {
    var g = Gpio.init();
    const label_len = @min("my-sensor".len, g.label_buf.len - 1);
    @memcpy(g.label_buf[0..label_len], "my-sensor"[0..label_len]);
    g.label_buf[label_len] = 0;

    var cfg = Gpio.Config{};
    cfg.label = @ptrCast(&g.label_buf);
    try std.testing.expectEqualStrings("my-sensor", std.mem.sliceTo(cfg.label, 0));
}
