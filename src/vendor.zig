//! Direct bindings to the official DeepRobotics Lite3 Motion SDK.
//!
//! The official `libdeeprobotics_legged_sdk_*.so` only exposes C++ symbols.
//! Instead of shipping the old hand-written C ABI wrapper, this module calls
//! the vendor methods through their Itanium C++ ABI symbol names and
//! constructs the objects in over-aligned byte buffers.
//!
//! The buffer sizes and the `Sender`/`UDPSocket` field offsets come from the
//! shipped vendor binaries (`Sender` is 248 bytes, `Receiver` is 368 bytes).
//! Re-check them if DeepRobotics publishes a new SDK ABI.
//!
//! The vendor library needs a libc-based process (it uses `malloc` and
//! `std::thread`), so the build links libc. The Zig side does not otherwise
//! depend on it.

const std = @import("std");
const linux = std.os.linux;
const types = @import("types.zig");

const sender_size = 248;
const receiver_size = 368;

/// `Sender::robot_cmd_` is 240 bytes, then `UDPSocket* udp_socket_`.
const sender_udp_offset = 240;
/// `BaseSocket::address` inside `UDPSocket`.
const udp_address_offset = 0xc;
/// `BaseSocket::sock` inside `UDPSocket`.
const udp_fd_offset = 0x20;

extern fn _ZN6SenderC1Ev(self: *anyopaque) void;
extern fn _ZN6SenderD1Ev(self: *anyopaque) void;
extern fn _ZN6Sender7SendCmdER8RobotCmd(self: *anyopaque, cmd: *const types.RobotCmd) void;
extern fn _ZN6Sender10ControlGetEj(self: *anyopaque, mode: u32) void;
extern fn _ZN6Sender16AllJointBackZeroEv(self: *anyopaque) void;
extern fn _ZN6Sender14RobotStateInitEv(self: *anyopaque) void;
extern fn _ZN6Sender6SetCmdEjj(self: *anyopaque, code: u32, value: u32) void;

extern fn _ZN8ReceiverC1Ev(self: *anyopaque) void;
extern fn _ZN8Receiver8GetStateEv(self: *anyopaque) *const types.RobotData;

fn makeAddress(ip: []const u8, port: u16) error{InvalidAddress}!linux.sockaddr.in {
    var octets: [4]u8 = undefined;
    var parts = std.mem.splitScalar(u8, ip, '.');

    var index: usize = 0;
    while (parts.next()) |part| : (index += 1) {
        if (index == octets.len) return error.InvalidAddress;
        octets[index] = std.fmt.parseInt(u8, part, 10) catch return error.InvalidAddress;
    }
    if (index != octets.len) return error.InvalidAddress;

    return .{
        .family = @intCast(linux.AF.INET),
        .port = std.mem.nativeToBig(u16, port),
        .addr = @bitCast(octets),
    };
}

pub const Sender = struct {
    storage: [sender_size]u8 align(16) = undefined,

    pub fn init(self: *Sender, ip: []const u8, port: u16) !void {
        const destination = try makeAddress(ip, port);

        @memset(&self.storage, 0);
        _ZN6SenderC1Ev(&self.storage);
        errdefer _ZN6SenderD1Ev(&self.storage);

        // The vendor default constructor connects to 192.168.1.120:43897.
        // Patch the socket address and reconnect to the requested endpoint,
        // which avoids constructing the std::string that the two-argument
        // C++ constructor would need.
        const udp_holder: *?*anyopaque = @ptrFromInt(@intFromPtr(&self.storage) + sender_udp_offset);
        const udp = udp_holder.* orelse return error.VendorInitFailed;

        const address: *linux.sockaddr.in = @ptrFromInt(@intFromPtr(udp) + udp_address_offset);
        address.* = destination;

        const fd: *const linux.fd_t = @ptrFromInt(@intFromPtr(udp) + udp_fd_offset);
        const rc = linux.connect(fd.*, @ptrCast(address), @sizeOf(linux.sockaddr.in));
        if (linux.errno(rc) != .SUCCESS) return error.ConnectFailed;
    }

    pub fn deinit(self: *Sender) void {
        _ZN6SenderD1Ev(&self.storage);
    }

    pub fn sendCmd(self: *Sender, cmd: *const types.RobotCmd) void {
        _ZN6Sender7SendCmdER8RobotCmd(&self.storage, cmd);
    }

    pub fn controlGet(self: *Sender, mode: types.ControlMode) void {
        _ZN6Sender10ControlGetEj(&self.storage, @backingInt(mode));
    }

    pub fn allJointBackZero(self: *Sender) void {
        _ZN6Sender16AllJointBackZeroEv(&self.storage);
    }

    pub fn robotStateInit(self: *Sender) void {
        _ZN6Sender14RobotStateInitEv(&self.storage);
    }

    pub fn setCmd(self: *Sender, code: u32, value: u32) void {
        _ZN6Sender6SetCmdEjj(&self.storage, code, value);
    }
};

pub const Receiver = struct {
    storage: [receiver_size]u8 align(16) = undefined,

    /// Constructing the vendor `Receiver` starts its receive thread, which
    /// binds 0.0.0.0:43897. There is no separate `StartWork()` call.
    pub fn init(self: *Receiver) void {
        @memset(&self.storage, 0);
        _ZN8ReceiverC1Ev(&self.storage);
    }

    /// Pointer to the vendor-owned state. It is updated by the receive thread.
    pub fn getState(self: *Receiver) *const types.RobotData {
        return _ZN8Receiver8GetStateEv(&self.storage);
    }

    /// Copies the state and retries if the receive thread updated `tick`
    /// during the copy. If the robot does not advance `tick`, this degrades
    /// to a plain copy, like the vendor demo.
    pub fn snapshot(self: *Receiver) types.RobotData {
        while (true) {
            const before = self.getState().tick;
            const copy = self.getState().*;
            if (self.getState().tick == before) return copy;
        }
    }

    // No deinit: the vendor thread is detached and keeps using the object.
    // The process exits with the receiver still alive, which is what the
    // vendor demo does too.
};
