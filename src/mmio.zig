const std = @import("std");
const linux = std.os.linux;

pub const MmioError = error{ open, close, arg };

pub const Mmio = struct {
    base: usize,
    size: usize,
    aligned_base: usize,
    aligned_size: usize,
    ptr: ?[*]u8,
    // Sentinel-terminated so errmsg() can hand out a real [:0]const u8.
    errmsg_buf: [96:0]u8 = @splat(0),
    c_errno: i32 = 0,

    pub fn init() Mmio {
        return .{ .base = 0, .size = 0, .aligned_base = 0, .aligned_size = 0, .ptr = null };
    }

    pub fn open(self: *Mmio, base: usize, size: usize) MmioError!void {
        return self.openAdvanced(base, size, "/dev/mem");
    }

    pub fn openAdvanced(self: *Mmio, base: usize, size: usize, path: [:0]const u8) MmioError!void {
        return self.openAdvancedAligned(base, size, path, std.heap.page_size_min);
    }

    /// Like `openAdvanced`, but lets the caller supply the system page size.
    /// The default (`std.heap.page_size_min`) is 4096 on Linux; pass the real
    /// page size on platforms/aarch64 kernels configured with 16K or 64K pages.
    pub fn openAdvancedAligned(self: *Mmio, base: usize, size: usize, path: [:0]const u8, page_size: usize) MmioError!void {
        if (size == 0 or page_size == 0 or !std.math.isPowerOfTwo(page_size)) return MmioError.arg;

        // Re-opening must not leak the previous mapping.
        self.close() catch {};
        self.* = .{
            .base = base,
            .size = size,
            .aligned_base = 0,
            .aligned_size = 0,
            .ptr = null,
            .errmsg_buf = @splat(0),
            .c_errno = 0,
        };

        self.aligned_base = base - (base % page_size);
        const delta = base - self.aligned_base;
        if (size > std.math.maxInt(usize) - delta) return MmioError.arg;
        self.aligned_size = size + delta;

        const fd_rc = linux.open(path.ptr, .{ .ACCMODE = .RDWR, .SYNC = true }, 0);
        if (linux.errno(fd_rc) != .SUCCESS) {
            self.c_errno = errnoOf(fd_rc);
            return self.setError("Opening memory", error.open);
        }
        const fd: i32 = @intCast(fd_rc);
        defer _ = linux.close(fd);

        const prot = linux.PROT{ .READ = true, .WRITE = true };
        const result = linux.mmap(
            null,
            self.aligned_size,
            prot,
            linux.MAP{ .TYPE = .SHARED },
            fd,
            @intCast(self.aligned_base),
        );
        if (linux.errno(result) != .SUCCESS) {
            self.c_errno = errnoOf(result);
            return self.setError("Mapping memory", error.open);
        }
        self.ptr = @ptrFromInt(result);
    }

    pub fn close(self: *Mmio) MmioError!void {
        if (self.ptr) |ptr| {
            const rc = linux.munmap(ptr, self.aligned_size);
            if (linux.errno(rc) != .SUCCESS) {
                // Keep the pointer: the mapping is still alive and must be
                // retried/freed, not orphaned.
                self.c_errno = errnoOf(rc);
                return self.setError("Unmapping memory", error.close);
            }
            self.ptr = null;
        }
        self.c_errno = 0;
    }

    pub fn getPtr(self: *Mmio) ?[*]u8 {
        if (self.ptr) |p| return p + (self.base - self.aligned_base);
        return null;
    }

    pub fn read8(self: *Mmio, offset: usize) MmioError!u8 {
        return (try self.volatilePtr(u8, offset)).*;
    }

    pub fn read16(self: *Mmio, offset: usize) MmioError!u16 {
        return (try self.volatilePtr(u16, offset)).*;
    }

    pub fn read32(self: *Mmio, offset: usize) MmioError!u32 {
        return (try self.volatilePtr(u32, offset)).*;
    }

    pub fn read64(self: *Mmio, offset: usize) MmioError!u64 {
        return (try self.volatilePtr(u64, offset)).*;
    }

    pub fn write8(self: *Mmio, offset: usize, value: u8) MmioError!void {
        (try self.volatilePtr(u8, offset)).* = value;
    }

    pub fn write16(self: *Mmio, offset: usize, value: u16) MmioError!void {
        (try self.volatilePtr(u16, offset)).* = value;
    }

    pub fn write32(self: *Mmio, offset: usize, value: u32) MmioError!void {
        (try self.volatilePtr(u32, offset)).* = value;
    }

    pub fn write64(self: *Mmio, offset: usize, value: u64) MmioError!void {
        (try self.volatilePtr(u64, offset)).* = value;
    }

    pub fn errmsg(self: *const Mmio) [:0]const u8 {
        return std.mem.sliceTo(&self.errmsg_buf, 0);
    }

    pub fn getErrno(self: *const Mmio) i32 {
        return self.c_errno;
    }

    /// Bounds- and alignment-checked volatile pointer to a `T` at `offset`.
    /// `alignCast` is required because the mapping itself is only byte-aligned
    /// while the callers access it through wider, more strictly aligned types.
    fn volatilePtr(self: *Mmio, comptime T: type, offset: usize) MmioError!*volatile T {
        self.c_errno = 0;
        const p = self.ptr orelse return self.setError("Invalid operation: memory not mapped", MmioError.arg);
        const off = offset + (self.base - self.aligned_base);
        const len = @sizeOf(T);
        if (off > self.aligned_size or len > self.aligned_size - off)
            return self.setError("MMIO access out of bounds", MmioError.arg);
        if (off % @alignOf(T) != 0)
            return self.setError("MMIO access is misaligned", MmioError.arg);
        return @ptrCast(@alignCast(p + off));
    }

    fn setError(self: *Mmio, msg: []const u8, err: MmioError) MmioError {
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

/// Decode the errno packed into a raw syscall return value.
fn errnoOf(rc: anytype) i32 {
    return @intFromEnum(linux.errno(rc));
}

fn strerror(err: u32) []const u8 {
    return switch (err) {
        1 => "Operation not permitted",
        2 => "No such file or directory",
        5 => "I/O error",
        6 => "No such device or address",
        9 => "Bad file descriptor",
        11 => "Resource temporarily unavailable",
        13 => "Permission denied",
        14 => "Bad address",
        16 => "Device or resource busy",
        19 => "No such device",
        22 => "Invalid argument",
        28 => "No space left on device",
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

test "Mmio.init() creates default state" {
    const m = Mmio.init();
    try std.testing.expectEqual(@as(usize, 0), m.base);
    try std.testing.expectEqual(@as(usize, 0), m.size);
    try std.testing.expectEqual(@as(usize, 0), m.aligned_base);
    try std.testing.expectEqual(@as(usize, 0), m.aligned_size);
    try std.testing.expect(m.ptr == null);
}

test "MmioError covers expected cases" {
    // Verify error set members exist
    const e1: MmioError = MmioError.open;
    const e2: MmioError = MmioError.close;
    try std.testing.expect(e1 != e2);
}

test "alignment math: page-aligned base" {
    // If base is page-aligned, aligned_base == base and aligned_size == size
    const page_size: usize = 4096;
    const base: usize = page_size * 10; // page-aligned
    const size: usize = 4096;

    const aligned_base = base - (base % page_size);
    const aligned_size = size + (base - aligned_base);

    try std.testing.expectEqual(base, aligned_base);
    try std.testing.expectEqual(size, aligned_size);
}

test "alignment math: non-page-aligned base" {
    // If base is NOT page-aligned, aligned_base < base
    const page_size: usize = 4096;
    const base: usize = page_size * 10 + 0x100; // offset within page
    const size: usize = 4096;

    const aligned_base = base - (base % page_size);
    const aligned_size = size + (base - aligned_base);

    try std.testing.expect(aligned_base < base);
    try std.testing.expectEqual(@as(usize, page_size * 10), aligned_base);
    try std.testing.expect(aligned_size > size);
    try std.testing.expectEqual(size + 0x100, aligned_size);
}

test "getPtr returns null when not mapped" {
    var m = Mmio.init();
    try std.testing.expect(m.getPtr() == null);
}

test "read without open returns arg error" {
    var m = Mmio.init();
    const result = m.read8(0);
    try std.testing.expectError(MmioError.arg, result);
}

test "write without open returns arg error" {
    var m = Mmio.init();
    const result = m.write8(0, 0xFF);
    try std.testing.expectError(MmioError.arg, result);
}

test "accesses past the mapping are rejected" {
    var m = Mmio.init();
    // Fake a mapping so the bounds check is what rejects the access.
    var backing: [64]u8 = @splat(0);
    m.ptr = &backing;
    m.base = 0x1000;
    m.aligned_base = 0x1000;
    m.aligned_size = 64;

    try std.testing.expectError(MmioError.arg, m.read32(62));
    try std.testing.expectError(MmioError.arg, m.write64(60, 0));
    try std.testing.expectError(MmioError.arg, m.read64(64));
    // A legal access at the very end still works.
    try std.testing.expectEqual(@as(u32, 0), try m.read32(60));
    // Failed bounds checks must produce a meaningful error message.
    try std.testing.expect(std.mem.indexOf(u8, m.errmsg(), "out of bounds") != null);
}

test "invalid MMIO mapping parameters are rejected" {
    var m = Mmio.init();
    try std.testing.expectError(MmioError.arg, m.openAdvancedAligned(0x1000, 0, "/dev/mem", 4096));
    try std.testing.expectError(MmioError.arg, m.openAdvancedAligned(0x1000, 4096, "/dev/mem", 0));
    try std.testing.expectError(MmioError.arg, m.openAdvancedAligned(0x1000, 4096, "/dev/mem", 3000));
}
