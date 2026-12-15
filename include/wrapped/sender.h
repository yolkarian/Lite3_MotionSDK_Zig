

#ifndef SENDER_WRAPPED_H_
#define SENDER_WRAPPED_H_

#include <stdbool.h>
#include <stdint.h>
#include "robot_types.h"

// Vendor compat: unprefixed macro names from the vendor sender.h.
#define SDK 2
#define ROBOT 1

#ifdef __cplusplus
extern "C" {
#endif

/// @brief Opaque handle to the Sender object
typedef void* SenderHandle;

/// @brief Create a Sender object with default IP and port
/// @return Handle to the created Sender object, or NULL on failure
SenderHandle Sender_create(void);

/// @brief Create a Sender object with specified IP and port
/// @param[in] ip The IP address to send data to (null-terminated string)
/// @param[in] port The port number to send data to
/// @return Handle to the created Sender object, or NULL on failure
SenderHandle Sender_createWithIpPort(const char* ip, uint16_t port);

/// @brief Destroy a Sender object
/// @param[in] handle Handle to the Sender object
void Sender_destroy(SenderHandle handle);

/// @brief Send RobotCmd through UDP socket. For joints with kp != 0, position
///        targets are clipped to the Lite3 joint limits (HipX [-0.530, 0.530],
///        HipY [-3.500, 0.320], Knee [0.349, 2.800] rad); joints with kp == 0
///        (zero-torque, damping, velocity or torque control) and all other
///        fields are sent unchanged.
/// @param[in] handle Handle to the Sender object
/// @param[in] robot_cmd Pointer to the RobotCmd struct to be sent
void Sender_sendCmd(SenderHandle handle, const RobotCmd* robot_cmd);

/// @brief Turn the Sender_sendCmd joint-limit clipping on or off
/// @param[in] handle Handle to the Sender object
/// @param[in] enabled true (default) clips position targets, false sends them unchanged
void Sender_setJointLimitClip(SenderHandle handle, bool enabled);

/// @brief Send control_get command with specified mode
/// @details SDK sends 0x114 and returns immediately. ROBOT sends a damping
///          command (kd = 5.0 on all joints), blocks for 2 s, then sends 0x113.
/// @param[in] handle Handle to the Sender object
/// @param[in] mode The mode of control_get command (SDK or ROBOT)
void Sender_controlGet(SenderHandle handle, uint32_t mode);

/// @brief Send 0x31010c05 to make all joints return to the zero position.
///        Does not acquire control; use Sender_robotStateInit for that.
/// @param[in] handle Handle to the Sender object
void Sender_allJointBackZero(SenderHandle handle);

/// @brief Return all joints to zero, then acquire SDK control
/// @details Sends 0x31010c05, blocks for 7 s, then sends 0x114 twice.
/// @param[in] handle Handle to the Sender object
void Sender_robotStateInit(SenderHandle handle);

/// @brief Set the value of a command
/// @param[in] handle Handle to the Sender object
/// @param[in] code The code of the command
/// @param[in] value The value to be set
void Sender_setCmd(SenderHandle handle, uint32_t code, uint32_t value);

#ifdef __cplusplus
}
#endif

#endif // SENDER_C_H_