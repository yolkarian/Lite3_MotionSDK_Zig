const motion_sdk = @import("lite3_motion");
pub fn main() void {
    const timer = motion_sdk.DRTimer_create();
    motion_sdk.DRTimer_destroy(timer);
}
