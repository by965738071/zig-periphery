const std = @import("std");
const linux = std.os.linux;

pub const MmioError = error{ open, close, arg };

pub const Mmio = struct {
    base: usize,
    size: usize,
    aligned_base: usize,
    aligned_size: usize,
    ptr: ?[*]u8,
    errmsg_buf: [96]u8 = @splat(0), //.{0},

    pub fn init() Mmio {
        return .{ .base = 0, .size = 0, .aligned_base = 0, .aligned_size = 0, .ptr = null };
    }

    pub fn open(self: *Mmio, base: usize, size: usize) MmioError!void {
        return self.openAdvanced(base, size, "/dev/mem");
    }

    pub fn openAdvanced(self: *Mmio, base: usize, size: usize, path: [:0]const u8) MmioError!void {
        self.* = .{ .base = base, .size = size, .aligned_base = 0, .aligned_size = 0, .ptr = null };

        const page_size = std.heap.page_size_min;
        self.aligned_base = base - (base % page_size);
        self.aligned_size = size + (base - self.aligned_base);

        const fd = linux.open(path.ptr, .{ .ACCMODE = .RDWR, .SYNC = true }, 0);
        if (fd < 0) return self.setError("Opening memory");

        const result = linux.mmap(null, self.aligned_size, linux.PROT.READ | linux.PROT.WRITE, linux.MAP{ .TYPE = .SHARED }, fd, @intCast(self.aligned_base));
        if (result == linux.MAP_FAILED) {
            linux.close(fd);
            return self.setError("Mapping memory");
        }
        self.ptr = @ptrCast(result);
        linux.close(fd);
    }

    pub fn close(self: *Mmio) MmioError!void {
        if (self.ptr) |ptr| {
            if (linux.munmap(ptr, self.aligned_size) < 0)
                return self.setError("Unmapping memory");
            self.ptr = null;
        }
    }

    pub fn getPtr(self: *Mmio) ?[*]u8 {
        if (self.ptr) |p| return p + (self.base - self.aligned_base);
        return null;
    }

    pub fn read8(self: *Mmio, offset: usize) MmioError!u8 {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 1 > self.aligned_size) return MmioError.arg;
        return @as(*volatile u8, @ptrCast(p + off)).*;
    }

    pub fn read16(self: *Mmio, offset: usize) MmioError!u16 {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 2 > self.aligned_size) return MmioError.arg;
        return @as(*volatile u16, @ptrCast(p + off)).*;
    }

    pub fn read32(self: *Mmio, offset: usize) MmioError!u32 {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 4 > self.aligned_size) return MmioError.arg;
        return @as(*volatile u32, @ptrCast(p + off)).*;
    }

    pub fn read64(self: *Mmio, offset: usize) MmioError!u64 {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 8 > self.aligned_size) return MmioError.arg;
        return @as(*volatile u64, @ptrCast(p + off)).*;
    }

    pub fn write8(self: *Mmio, offset: usize, value: u8) MmioError!void {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 1 > self.aligned_size) return MmioError.arg;
        @as(*volatile u8, @ptrCast(p + off)).* = value;
    }

    pub fn write16(self: *Mmio, offset: usize, value: u16) MmioError!void {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 2 > self.aligned_size) return MmioError.arg;
        @as(*volatile u16, @ptrCast(p + off)).* = value;
    }

    pub fn write32(self: *Mmio, offset: usize, value: u32) MmioError!void {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 4 > self.aligned_size) return MmioError.arg;
        @as(*volatile u32, @ptrCast(p + off)).* = value;
    }

    pub fn write64(self: *Mmio, offset: usize, value: u64) MmioError!void {
        const p = self.ptr orelse return MmioError.arg;
        const off = offset + (self.base - self.aligned_base);
        if (off + 8 > self.aligned_size) return MmioError.arg;
        @as(*volatile u64, @ptrCast(p + off)).* = value;
    }

    pub fn errmsg(self: *Mmio) [:0]const u8 {
        return @ptrCast(&self.errmsg_buf);
    }

    fn setError(self: *Mmio, msg: []const u8) MmioError {
        @memcpy(self.errmsg_buf[0..@min(msg.len, 95)], msg[0..@min(msg.len, 95)]);
        return MmioError.open;
    }
};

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
