const std = @import("std");

pub const MAJOR: u32 = 2;
pub const MINOR: u32 = 5;
pub const PATCH: u32 = 0;
pub const COMMIT: [*:0]const u8 = "unknown";

pub const Version = struct {
    major: u32,
    minor: u32,
    patch: u32,
    commit_id: ?[*:0]const u8,
};

pub fn version() []const u8 {
    return "v" ++ std.fmt.comptimePrint("{d}.{d}.{d}", .{ MAJOR, MINOR, PATCH });
}

pub fn versionInfo() Version {
    return .{
        .major = MAJOR,
        .minor = MINOR,
        .patch = PATCH,
        .commit_id = COMMIT,
    };
}

// ============================================================================
// Tests
// ============================================================================

test "version constants are valid" {
    try std.testing.expect(MAJOR > 0 or MINOR > 0 or PATCH > 0);
    try std.testing.expectEqual(@as(u32, 2), MAJOR);
    try std.testing.expectEqual(@as(u32, 5), MINOR);
    try std.testing.expectEqual(@as(u32, 0), PATCH);
}

test "version() returns formatted string" {
    const v = version();
    try std.testing.expect(v.len > 0);
    try std.testing.expectEqual(@as(u8, 'v'), v[0]);
}

test "versionInfo() returns correct fields" {
    const info = versionInfo();
    try std.testing.expectEqual(@as(u32, 2), info.major);
    try std.testing.expectEqual(@as(u32, 5), info.minor);
    try std.testing.expectEqual(@as(u32, 0), info.patch);
    try std.testing.expect(info.commit_id != null);
}
