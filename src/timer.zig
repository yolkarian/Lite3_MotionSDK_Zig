//! Monotonic 1 kHz pacing clock, equivalent to the vendor `DRTimer`.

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
        if (interval_ms == 0 or interval_ms > 999) return error.InvalidInterval;
        return .{
            .interval_ns = @as(u64, interval_ms) * std.time.ns_per_ms,
            .next_ns = try monotonicNs(),
        };
    }

    /// Blocks until the next tick.
    pub fn wait(self: *Timer) void {
        self.next_ns += self.interval_ns;

        while (true) {
            const now = monotonicNs() catch return;
            if (now >= self.next_ns) return;

            const remaining = self.next_ns - now;
            var request = linux.timespec{
                .sec = @intCast(remaining / std.time.ns_per_s),
                .nsec = @intCast(remaining % std.time.ns_per_s),
            };
            if (linux.errno(linux.nanosleep(&request, null)) == .INTR) continue;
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
