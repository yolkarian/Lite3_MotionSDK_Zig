#ifndef RECEIVER_WRAPPED_H_
#define RECEIVER_WRAPPED_H_

#include "robot_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/// @brief Opaque struct for the Receiver object
typedef struct ReceiverHandle ReceiverHandle;

/// @brief Callback function type for receiving data
/// @param instruction Instruction type (e.g., 0x0906)
/// @param user_data User-defined data passed to the callback
typedef void (*ReceiverCallback)(int instruction, void* user_data);

/// @brief Create a new Receiver object
/// @return Pointer to the ReceiverHandle, or NULL on failure
ReceiverHandle* Receiver_create(void);

/// @brief Destroy a Receiver object
/// @param handle Pointer to the ReceiverHandle
void Receiver_destroy(ReceiverHandle* handle);

/// @brief Start the receiving process
/// @details Vendor compat: Receiver_create already starts the receive thread,
///          so this is a no-op.
/// @param handle Pointer to the ReceiverHandle
void Receiver_startWork(ReceiverHandle* handle);

/// @brief Register a callback function
/// @details The callback runs on the receive thread. When this returns, the
///          previous callback is not running and will not be called again.
///          It may also be called from inside a callback.
/// @param handle Pointer to the ReceiverHandle
/// @param callback Callback function to be called with received data
/// @param user_data User-defined data to pass to the callback
void Receiver_registerCallback(ReceiverHandle* handle, ReceiverCallback callback, void* user_data);

/// @brief Get the received robot state data
/// @details Vendor compat: kept for the vendor GetState() pointer pattern. The
///          pointed-to state is overwritten by the receive thread on every
///          0x0906 packet, so a read through it can mix two packets. Use
///          Receiver_copyState for a consistent snapshot.
/// @param handle Pointer to the ReceiverHandle
/// @return Pointer to the RobotData structure
RobotData* Receiver_getState(ReceiverHandle* handle);

/// @brief Copy a consistent snapshot of the newest robot state
/// @param handle Pointer to the ReceiverHandle
/// @param out Destination for the snapshot
void Receiver_copyState(ReceiverHandle* handle, RobotData* out);

#ifdef __cplusplus
}
#endif

#endif // RECEIVER_WRAPPER_H_