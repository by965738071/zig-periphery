//! Shared syscall glue used by every module: errno decoding, the `strerror`
//! table and the `ioctl` wrapper.
//!
//! These three helpers used to be copy-pasted into seven modules, with
//! slightly different `strerror` tables: a code covered by one module was
//! reported as "Unknown error" by another. The table here is the union of the
//! old ones, so no message regressed while every module now names the same
//! errno the same way.
//!
//! This is an internal module: it is compiled and tested by `zig build`, but
//! not installed as a library and not meant to be imported by users.
//!
//! Note: Zig also runs the tests of an imported file whenever that import gets
//! semantically analyzed, so these four tests additionally appear in some
//! module test runs (it depends on whether a module's tests reach the helpers).
//! The dedicated `error` target in `build.zig` guarantees they always run.

const std = @import("std");
const linux = std.os.linux;

/// Decode the errno packed into a raw syscall return value (0 = success).
///
/// `std.os.linux.errno` only looks at negative values in `-4095..-1`; a
/// non-negative return (including a real pointer) yields 0.
pub fn errnoOf(rc: anytype) i32 {
    return @backingInt(linux.errno(rc));
}

/// Call `ioctl` and return its result as a signed value so `rc < 0` works.
pub fn ioctlSimple(fd: i32, request: u32, arg: usize) isize {
    return @bitCast(linux.ioctl(fd, request, arg));
}

/// Human-readable name for a Linux errno value.
///
/// Codes in the table below are spelled out because libc's `strerror` is not
/// available (no libc dependency). Anything else falls back to the
/// `std.os.linux.E` tag name (`NOENT`, `NXIO`, ...), or "Unknown error" when
/// the value is too large to be a tag.
pub fn strerror(err: u32) []const u8 {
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
        else => blk: {
            if (err > std.math.maxInt(u16)) break :blk "Unknown error";
            const Tag = @typeInfo(linux.E).@"enum".tag_type;
            break :blk std.enums.tagName(linux.E, @fromBackingInt(@intCast(@as(Tag, @intCast(err))))) orelse "Unknown error";
        },
    };
}

// ============================================================================
// Tests
// ============================================================================

test "strerror names the codes every module needs" {
    try std.testing.expectEqualStrings("Success", strerror(0));
    try std.testing.expectEqualStrings("Permission denied", strerror(13));
    try std.testing.expectEqualStrings("Invalid argument", strerror(22));
    try std.testing.expectEqualStrings("Inappropriate ioctl for device", strerror(25));
    try std.testing.expectEqualStrings("No space left on device", strerror(28));
    try std.testing.expectEqualStrings("Broken pipe", strerror(32));
}

test "strerror keeps the codes only some modules used to know" {
    // Each of these was missing from at least one module's copy of the table,
    // so it used to print the raw tag name instead of the description.
    const cases = [_]struct { err: u32, text: []const u8 }{
        .{ .err = 3, .text = "No such process" },
        .{ .err = 7, .text = "Argument list too long" },
        .{ .err = 8, .text = "Exec format error" },
        .{ .err = 10, .text = "No child processes" },
        .{ .err = 12, .text = "Out of memory" },
        .{ .err = 27, .text = "File too large" },
        .{ .err = 30, .text = "Read-only file system" },
        .{ .err = 38, .text = "Function not implemented" },
    };
    for (cases) |c| try std.testing.expectEqualStrings(c.text, strerror(c.err));
}

test "strerror falls back to the errno tag name, then to a generic message" {
    // Not in the table: the tag name from std.os.linux.E is used.
    try std.testing.expectEqualStrings("NAMETOOLONG", strerror(36));
    try std.testing.expectEqualStrings("Unknown error", strerror(9999));
    try std.testing.expectEqualStrings("Unknown error", strerror(0xFFFF_FFFF));
}

test "errnoOf decodes packed syscall returns" {
    // A failed syscall reports -errno, a success reports the raw value.
    try std.testing.expectEqual(@as(i32, 2), errnoOf(@as(usize, @bitCast(@as(isize, -2)))));
    try std.testing.expectEqual(@as(i32, 9), errnoOf(@as(usize, @bitCast(@as(isize, -9)))));
    try std.testing.expectEqual(@as(i32, 0), errnoOf(@as(usize, 0)));
    try std.testing.expectEqual(@as(i32, 2), errnoOf(@as(isize, -2)));
    // Not an errno range: treated as success (this is how a valid pointer
    // return is decoded).
    try std.testing.expectEqual(@as(i32, 0), errnoOf(@as(isize, 4096)));
}
