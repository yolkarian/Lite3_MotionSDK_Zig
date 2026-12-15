#include "lite3_motion_sdk.h"
// Double-include to verify header include guards.
#include "motionexample.h"
#include "wrapped.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#define STATE_PORT 43897

static int failures = 0;

static void check(int condition, const char *message) {
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        failures++;
    }
}

static int near_value(double a, double b, double epsilon) {
    double difference = a - b;
    if (difference < 0) difference = -difference;
    return difference <= epsilon;
}

static uint32_t read_u32_le(const unsigned char *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void write_u32_le(unsigned char *p, uint32_t value) {
    p[0] = (unsigned char)(value & 0xff);
    p[1] = (unsigned char)((value >> 8) & 0xff);
    p[2] = (unsigned char)((value >> 16) & 0xff);
    p[3] = (unsigned char)((value >> 24) & 0xff);
}

static int bind_loopback(uint16_t *port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    struct sockaddr_in address;
    memset(&address, 0, sizeof address);
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (bind(fd, (struct sockaddr *)&address, sizeof address) < 0) {
        close(fd);
        return -1;
    }

    socklen_t length = sizeof address;
    if (getsockname(fd, (struct sockaddr *)&address, &length) < 0) {
        close(fd);
        return -1;
    }
    *port = ntohs(address.sin_port);
    return fd;
}

static int receive_timeout(int fd, unsigned char *buffer, size_t capacity,
                           int timeout_ms) {
    struct timeval timeout;
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout);

    ssize_t received = recvfrom(fd, buffer, capacity, 0, NULL, NULL);
    return (int)received;
}

static int socket_errors = 0;
static int expected_error_code = 0;
static int expected_error_hits = 0;

static void on_socket_error(int code, const char *message) {
    fprintf(stderr, "socket error %d: %s\n", code, message);
    socket_errors++;
}

static void on_expected_error(int code, const char *message) {
    (void)message;
    expected_error_code = code;
    expected_error_hits++;
}

struct ReceiverTestCtx {
    ReceiverHandle *handle;
    RobotData *held_state;
    volatile int updates;
    volatile int saw_synthetic;
    volatile int copy_ok;
};

static int is_synthetic_state(const RobotData *st) {
    return st->tick == 99 && st->imu.timestamp == 123 &&
           st->joint_data.joint_data[3].position == -0.5f &&
           st->contact_force.leg_force[7] == 12.5;
}

static void on_receiver_update(int code, void *user_data) {
    struct ReceiverTestCtx *ctx = (struct ReceiverTestCtx *)user_data;
    if (code != 0x0906 || ctx == NULL) return;
    ctx->updates++;
    // Verify the held pointer updates live on the exact packet that arrived
    // (works deterministically even when a real robot is streaming on 43897).
    if (is_synthetic_state(ctx->held_state)) ctx->saw_synthetic = 1;
    RobotData copy;
    Receiver_copyState(ctx->handle, &copy);
    if (is_synthetic_state(&copy)) ctx->copy_ok = 1;
}

static volatile int raw_messages = 0;
static volatile int text_messages = 0;

static void on_text_message(const char *message, const char *host,
                            uint16_t port, void *user_data) {
    (void)host;
    (void)port;
    (void)user_data;
    if (strcmp(message, "world") == 0) text_messages++;
}

static void on_raw_message(const char *buffer, int length, const char *host,
                           uint16_t port, void *user_data) {
    (void)host;
    (void)port;
    (void)user_data;
    if (length == 5 && memcmp(buffer, "world", 5) == 0) raw_messages++;
}

static void test_sender(void) {
    uint16_t port = 0;
    int listener = bind_loopback(&port);
    check(listener >= 0, "bind sender listener");

    SenderHandle sender = Sender_createWithIpPort("localhost", port);
    check(sender != NULL, "Sender_createWithIpPort");

    RobotCmd command;
    memset(&command, 0, sizeof command);
    command.joint_cmd[0].position = 1.5f;  // HipX above upper limit, kp != 0
    command.joint_cmd[0].kp = 30.0f;
    command.joint_cmd[1].position = -1.0f; // HipY inside limits, kp != 0
    command.joint_cmd[1].kp = 30.0f;
    command.joint_cmd[2].kp = 30.0f;       // Knee at 0.0 below lower limit, kp != 0
    command.joint_cmd[5].kd = 2.5f;        // Knee at 0.0 with kp == 0 -> stays 0.0
    command.joint_cmd[11].kp = 42.0f;

    unsigned char buffer[2048];
    Sender_sendCmd(sender, &command);
    int length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12 + (int)sizeof(RobotCmd), "sendCmd length");
    check(read_u32_le(buffer) == 0x111, "sendCmd code");
    check(read_u32_le(buffer + 4) == sizeof(RobotCmd), "sendCmd size");
    check(buffer[8] == 1, "sendCmd type");
    RobotCmd sent;
    memcpy(&sent, buffer + 12, sizeof sent);
    check(sent.joint_cmd[0].position == 0.530f, "sendCmd clips HipX to upper limit");
    check(sent.joint_cmd[1].position == -1.0f, "sendCmd keeps in-range HipY");
    check(sent.joint_cmd[2].position == 0.349f, "sendCmd clips Knee to lower limit");
    check(sent.joint_cmd[5].position == 0.0f, "sendCmd leaves kp == 0 Knee unclipped");
    check(sent.joint_cmd[11].kp == 42.0f, "sendCmd keeps gains");

    Sender_setJointLimitClip(sender, false);
    Sender_sendCmd(sender, &command);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12 + (int)sizeof(RobotCmd) &&
              memcmp(buffer + 12, &command, sizeof command) == 0,
          "sendCmd unclipped after Sender_setJointLimitClip(false)");
    Sender_setJointLimitClip(sender, true);

    Sender_controlGet(sender, SDK);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12, "controlGet SDK length");
    check(read_u32_le(buffer) == 0x114, "controlGet SDK code");
    check(buffer[8] == 0, "controlGet SDK type");

    Sender_allJointBackZero(sender);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12, "allJointBackZero length");
    check(read_u32_le(buffer) == 0x31010c05, "allJointBackZero code");
    check(buffer[8] == 0, "allJointBackZero type");

    Sender_setCmd(sender, 0x1234, 7);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12, "setCmd length");
    check(read_u32_le(buffer) == 0x1234, "setCmd code");
    check(read_u32_le(buffer + 4) == 7, "setCmd value");
    check(buffer[8] == 0, "setCmd type");

    // Verify controlGet(ROBOT) sends damping (kd = 5.0) before 0x113.
    Sender_controlGet(sender, ROBOT);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12 + (int)sizeof(RobotCmd), "controlGet ROBOT damp length");
    check(read_u32_le(buffer) == 0x111, "controlGet ROBOT damp code");
    RobotCmd damp;
    memcpy(&damp, buffer + 12, sizeof damp);
    int damp_ok = 1;
    for (int i = 0; i < 12; i++) {
        if (damp.joint_cmd[i].position != 0.0f ||
            damp.joint_cmd[i].velocity != 0.0f ||
            damp.joint_cmd[i].torque != 0.0f ||
            damp.joint_cmd[i].kp != 0.0f || damp.joint_cmd[i].kd != 5.0f) {
            damp_ok = 0;
        }
    }
    check(damp_ok, "controlGet ROBOT kd == 5.0 damping");

    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12, "controlGet ROBOT release length");
    check(read_u32_le(buffer) == 0x113, "controlGet ROBOT release code");
    check(buffer[8] == 0, "controlGet ROBOT release type");

    Sender_destroy(sender);
    close(listener);
    printf("ok sender\n");
}

static void test_receiver(void) {
    ReceiverHandle *receiver = Receiver_create();
    check(receiver != NULL, "Receiver_create");

    // Acquire state pointer ONCE at startup (same pattern as original main.c).
    struct ReceiverTestCtx ctx;
    memset(&ctx, 0, sizeof ctx);
    ctx.handle = receiver;
    ctx.held_state = Receiver_getState(receiver);
    check(ctx.held_state != NULL, "Receiver_getState at startup");

    Receiver_registerCallback(receiver, on_receiver_update, &ctx);
    Receiver_startWork(receiver);

    int sender = socket(AF_INET, SOCK_DGRAM, 0);
    check(sender >= 0, "receiver sender socket");

    RobotData state;
    memset(&state, 0, sizeof state);
    state.tick = 99;
    state.imu.timestamp = 123;
    state.joint_data.joint_data[3].position = -0.5f;
    state.contact_force.leg_force[7] = 12.5;

    unsigned char packet[12 + sizeof(RobotData)];
    memset(packet, 0, sizeof packet);
    write_u32_le(packet, 0x0906);
    write_u32_le(packet + 4, sizeof(RobotData));
    packet[8] = 1;
    memcpy(packet + 12, &state, sizeof state);

    struct sockaddr_in address;
    memset(&address, 0, sizeof address);
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(STATE_PORT);

    for (int attempt = 0; attempt < 100 && !(ctx.saw_synthetic && ctx.copy_ok); attempt++) {
        sendto(sender, packet, sizeof packet, 0, (struct sockaddr *)&address,
               sizeof address);
        usleep(10000);
    }

    check(ctx.updates > 0, "receiver callback");
    check(ctx.saw_synthetic, "held Receiver_getState pointer updated live");
    check(ctx.copy_ok, "Receiver_copyState snapshot");
    check(ctx.held_state->tick != 0, "held pointer tick non-zero");

    Receiver_destroy(receiver);
    close(sender);
    printf("ok receiver\n");
}

static void test_timer(void) {
    DRTimerHandle *uninit = DRTimer_create();
    check(DRTimer_interrupt(uninit) == true, "uninitialized timer returns true");
    DRTimer_destroy(uninit);

    DRTimerHandle *timer = DRTimer_create();
    check(timer != NULL, "DRTimer_create");
    DRTimer_init(timer, 1);

    double start = DRTimer_getCurrentTime(timer);
    for (int tick = 0; tick < 1000; tick++) {
        check(DRTimer_interrupt(timer) == false, "DRTimer_interrupt false");
    }
    double elapsed = DRTimer_getIntervalTime(timer, start);
    check(elapsed >= 0.9 && elapsed <= 2.0, "timer 1 kHz pacing");

    // Verify missed ticks after a 200 ms blocking call do not burst.
    DRTimerHandle *delayed = DRTimer_create();
    DRTimer_init(delayed, 1);
    usleep(200000);
    double delayed_start = DRTimer_getCurrentTime(delayed);
    for (int tick = 0; tick < 200; tick++) {
        (void)DRTimer_interrupt(delayed);
    }
    double delayed_elapsed = DRTimer_getIntervalTime(delayed, delayed_start);
    check(delayed_elapsed >= 0.18 && delayed_elapsed <= 0.5,
          "DRTimer no catch-up burst");
    DRTimer_destroy(delayed);

    // Intervals >= 1000 ms must also initialize cleanly.
    DRTimer_init(timer, 1000);
    DRTimer_destroy(timer);

    printf("ok timer (%.3f s for 1000 ticks, %.3f s after 200ms stall)\n",
           elapsed, delayed_elapsed);
}

static void test_command(void) {
    CommandHandle value = Command_CreateWithValue(0x42, 7);
    check(value != NULL, "Command_CreateWithValue");
    check(Command_GetCode(value) == 0x42, "command value code");
    check(Command_GetValue(value) == 7, "command value");
    check(Command_GetParametersSize(value) == 0, "command value size");
    Command_Destroy(value);

    int payload = 123;
    CommandHandle parameters =
        Command_CreateWithParameters(0x43, sizeof payload, &payload);
    check(parameters != NULL, "Command_CreateWithParameters");
    check(Command_GetCode(parameters) == 0x43, "command params code");
    check(Command_GetParametersSize(parameters) == sizeof payload,
          "command params size");
    check(Command_GetParameters(parameters) == &payload,
          "command params pointer");
    Command_Destroy(parameters);
    printf("ok command\n");
}

static void test_udp_socket(void) {
    uint16_t port = 0;
    int listener = bind_loopback(&port);
    check(listener >= 0, "udp socket listener");

    UDPSocketHandle *sender = UDPSocket_Create(-1, on_socket_error, 0);
    check(sender != NULL, "UDPSocket_Create unconnected");
    UDPSocket_SendTo(sender, "hello", 5, "127.0.0.1", port, on_socket_error);
    unsigned char buffer[64];
    int length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 5 && memcmp(buffer, "hello", 5) == 0, "UDPSocket_SendTo");
    UDPSocket_Destroy(sender);
    close(listener);

    uint16_t bound_port = 0;
    int fd = bind_loopback(&bound_port);
    check(fd >= 0, "udp socket bound fd");
    UDPSocketHandle *receiver = UDPSocket_Create(fd, on_socket_error, 0);
    check(receiver != NULL, "UDPSocket_Create bound");
    UDPSocket_SetOnMessageReceived(receiver, on_text_message, NULL);
    UDPSocket_SetOnRawMessageReceived(receiver, on_raw_message, NULL);

    int sender_fd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in address;
    memset(&address, 0, sizeof address);
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(bound_port);

    for (int attempt = 0; attempt < 100 && (raw_messages == 0 || text_messages == 0);
         attempt++) {
        sendto(sender_fd, "world", 5, 0, (struct sockaddr *)&address,
               sizeof address);
        usleep(20000);
    }
    check(text_messages > 0, "UDPSocket text callback");
    check(raw_messages > 0, "UDPSocket raw callback");

    UDPSocket_Destroy(receiver);
    check(fcntl(fd, F_GETFD) != -1, "UDPSocket_Destroy leaves a borrowed fd open");
    close(fd);
    close(sender_fd);

    // Trigger ICMP Port Unreachable (POLLERR) on a connected UDP socket and
    // verify the receive loop clears SO_ERROR and exits cleanly on destroy.
    uint16_t closed_port = 0;
    int temp_fd = bind_loopback(&closed_port);
    close(temp_fd);
    UDPSocketHandle *conn = UDPSocket_Create(-1, on_socket_error, 1);
    check(conn != NULL, "UDPSocket_Create connected");
    UDPSocket_Connect(conn, "127.0.0.1", closed_port, on_socket_error);
    (void)UDPSocket_Send(conn, "ping", 4);
    usleep(50000);
    UDPSocket_Destroy(conn);

    printf("ok udp socket\n");
}

static void test_udp_server(void) {
    UDPServerHandle *server = UDPServer_create();
    check(server != NULL, "UDPServer_create");
    UDPServer_bind_port(server, 0, on_socket_error);
    UDPServer_set_broadcast(server, on_socket_error);

    expected_error_hits = 0;
    expected_error_code = 0;
    UDPServer_bind(NULL, "127.0.0.1", 0, on_expected_error);
    check(expected_error_hits == 1 && expected_error_code == EINVAL,
          "UDPServer_bind NULL server EINVAL");

    expected_error_hits = 0;
    expected_error_code = 0;
    UDPServer_bind(server, NULL, 0, on_expected_error);
    check(expected_error_hits == 1 && expected_error_code == EINVAL,
          "UDPServer_bind NULL ipv4 EINVAL");

    expected_error_hits = 0;
    expected_error_code = 0;
    UDPServer_bind_port(server, -1, on_expected_error);
    check(expected_error_hits == 1 && expected_error_code == EINVAL,
          "UDPServer_bind_port invalid port EINVAL");

    expected_error_hits = 0;
    expected_error_code = 0;
    UDPServer_set_broadcast(NULL, on_expected_error);
    check(expected_error_hits == 1 && expected_error_code == EINVAL,
          "UDPServer_set_broadcast NULL server EINVAL");

    UDPServer_destroy(server);
    printf("ok udp server\n");
}

static void test_motion(void) {
    RobotCmd command;
    memset(&command, 0, sizeof command);
    RobotData state;
    memset(&state, 0, sizeof state);
    state.imu.timestamp = 1;
    // Non-zero joint positions verify pass-by-value LegData ABI across C -> Zig.
    state.joint_data.fl_leg[1].position = 1.25f;
    state.joint_data.hr_leg[2].position = -2.5f;

    getInitData(state.joint_data, 0.0);
    preStandUp(&command, 0.0, &state);
    check(command.joint_cmd[0].kp == 60.0f, "preStandUp kp");
    check(command.joint_cmd[0].kd == 0.7f, "preStandUp kd");
    check(near_value(command.fl_leg[1].position, 1.25, 1e-6),
          "preStandUp fl_leg[1] start position");
    check(near_value(command.hr_leg[2].position, -2.5, 1e-6),
          "preStandUp hr_leg[2] start position");

    standUp(&command, 10.0, &state);
    check(command.joint_cmd[0].kp == 80.0f, "standUp kp");
    check(near_value(command.joint_cmd[1].position, -42.0 * kDegree2Radian,
                     1e-5),
          "standUp pitch");

    double position = 0, next = 0, next2 = 0;
    cubicSpline(0, 0, 1, 0, 1.0, 0.001, 1.0, &position, &next, &next2);
    check(near_value(position, 1.0, 1e-9), "cubicSpline endpoint");

    double initial[3] = {0.1, 0.2, 0.3};
    double final[3] = {0.4, 0.5, 0.6};
    swingToAngle(initial, final, 1.0, 0.0, 0.001, 0, &command, &state);
    check(command.joint_cmd[0].kp == 60.0f, "swingToAngle kp");
    check(near_value(command.joint_cmd[0].position, 0.1, 1e-6),
          "swingToAngle start position");

    printf("ok motion\n");
}

int main(void) {
    test_sender();
    test_receiver();
    test_timer();
    test_command();
    test_udp_socket();
    test_udp_server();
    test_motion();

    if (socket_errors != 0) {
        fprintf(stderr, "FAIL: %d socket errors\n", socket_errors);
        failures++;
    }
    if (failures != 0) {
        fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    printf("ok all\n");
    return 0;
}
