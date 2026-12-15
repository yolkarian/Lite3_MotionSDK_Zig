//! Monotonic pacing clock, equivalent to the vendor `DRTimer`.

const std = @import("std");
const linux = std.os.linux;

pub const Error = error{
    InvalidInterval,
    ClockFailed,
};

fn monotonicNs() Error!u64 {
    var ts: linux.timespec = undefined;
    const rc = linux.clock_gettime(.MONOTONIC, &ts);
    if (linux.errno(rc) != .SUCCESS) return error.ClockFailed;

    const secs: u64 = @intCast(ts.sec);
    const nanos: u64 = @intCast(ts.nsec);
    return secs * std.time.ns_per_s + nanos;
}

fn seconds(nanoseconds: u64) f64 {
    return @as(f64, @floatFromInt(nanoseconds)) / @as(f64, std.time.ns_per_s);
}

pub const Timer = struct {
    interval_ns: u64,
    next_ns: u64,

    pub fn init(interval_ms: u32) Error!Timer {
        if (interval_ms == 0) return error.InvalidInterval;
        return .{
            .interval_ns = @as(u64, interval_ms) * std.time.ns_per_ms,
            .next_ns = try monotonicNs(),
        };
    }

    /// Blocks until the next tick. Missed intervals (for example during the
    /// seven-second `robotStateInit()` call) are drained in one step, matching
    /// Linux `timerfd` so the loop never bursts catch-up ticks.
    pub fn wait(self: *Timer) void {
        const now = monotonicNs() catch return;
        const next = self.next_ns + self.interval_ns;
        if (now >= next) {
            const missed = (now - self.next_ns) / self.interval_ns;
            self.next_ns += missed * self.interval_ns;
            return;
        }
        self.next_ns = next;

        const target = linux.timespec{
            .sec = @intCast(self.next_ns / std.time.ns_per_s),
            .nsec = @intCast(self.next_ns % std.time.ns_per_s),
        };
        while (true) {
            const rc = linux.clock_nanosleep(.MONOTONIC, .{ .ABSTIME = true }, &target, null);
            if (linux.errno(rc) == .INTR) continue;
            return;
        }
    }

    pub fn currentTime(self: *const Timer) f64 {
        _ = self;
        return seconds(monotonicNs() catch unreachable);
    }

    pub fn intervalTime(self: *const Timer, start_time: f64) f64 {
        return self.currentTime() - start_time;
    }
};
