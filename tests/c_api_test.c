#include "lite3_motion_sdk.h"

#include <arpa/inet.h>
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

static void on_socket_error(int code, const char *message) {
    fprintf(stderr, "socket error %d: %s\n", code, message);
    socket_errors++;
}

static volatile int receiver_updates = 0;

static void on_receiver_update(int code, void *user_data) {
    (void)user_data;
    if (code == 0x0906) receiver_updates++;
}

static volatile int raw_messages = 0;

static void on_raw_message(const char *buffer, int length, const char *host,
                           uint16_t port, void *user_data) {
    (void)buffer;
    (void)length;
    (void)host;
    (void)port;
    (void)user_data;
    raw_messages++;
}

static void test_sender(void) {
    uint16_t port = 0;
    int listener = bind_loopback(&port);
    check(listener >= 0, "bind sender listener");

    SenderHandle sender = Sender_createWithIpPort("localhost", port);
    check(sender != NULL, "Sender_createWithIpPort");

    RobotCmd command;
    memset(&command, 0, sizeof command);
    command.joint_cmd[0].position = 1.5f;
    command.joint_cmd[11].kp = 42.0f;

    unsigned char buffer[2048];
    Sender_sendCmd(sender, &command);
    int length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12 + (int)sizeof(RobotCmd), "sendCmd length");
    check(read_u32_le(buffer) == 0x111, "sendCmd code");
    check(read_u32_le(buffer + 4) == sizeof(RobotCmd), "sendCmd size");
    check(buffer[8] == 1, "sendCmd type");
    check(memcmp(buffer + 12, &command, sizeof command) == 0, "sendCmd payload");

    Sender_controlGet(sender, 2);
    length = receive_timeout(listener, buffer, sizeof buffer, 1000);
    check(length == 12, "controlGet length");
    check(read_u32_le(buffer) == 0x114, "controlGet code");
    check(buffer[8] == 0, "controlGet type");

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

    Sender_destroy(sender);
    close(listener);
    printf("ok sender\n");
}

static void test_receiver(void) {
    ReceiverHandle *receiver = Receiver_create();
    check(receiver != NULL, "Receiver_create");
    Receiver_registerCallback(receiver, on_receiver_update, NULL);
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

    for (int attempt = 0; attempt < 100 && receiver_updates == 0; attempt++) {
        sendto(sender, packet, sizeof packet, 0, (struct sockaddr *)&address,
               sizeof address);
        usleep(20000);
    }

    check(receiver_updates > 0, "receiver callback");
    RobotData *received = Receiver_getState(receiver);
    check(received != NULL, "Receiver_getState");
    if (received != NULL) {
        check(received->tick == 99, "state tick");
        check(received->imu.timestamp == 123, "state imu");
        check(received->joint_data.joint_data[3].position == -0.5f, "state joint");
        check(received->contact_force.leg_force[7] == 12.5, "state force");
    }

    Receiver_destroy(receiver);
    close(sender);
    printf("ok receiver\n");
}

static void test_timer(void) {
    DRTimerHandle *timer = DRTimer_create();
    check(timer != NULL, "DRTimer_create");
    DRTimer_init(timer, 1);

    double start = DRTimer_getCurrentTime(timer);
    for (int tick = 0; tick < 1000; tick++) {
        (void)DRTimer_interrupt(timer);
    }
    double elapsed = DRTimer_getIntervalTime(timer, start);
    check(elapsed >= 0.9 && elapsed <= 2.0, "timer 1 kHz pacing");
    printf("ok timer (%.3f s for 1000 ticks)\n", elapsed);

    DRTimer_destroy(timer);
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
    UDPSocket_SetOnRawMessageReceived(receiver, on_raw_message, NULL);

    int sender_fd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in address;
    memset(&address, 0, sizeof address);
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(bound_port);

    for (int attempt = 0; attempt < 100 && raw_messages == 0; attempt++) {
        sendto(sender_fd, "world", 5, 0, (struct sockaddr *)&address,
               sizeof address);
        usleep(20000);
    }
    check(raw_messages > 0, "UDPSocket raw callback");

    UDPSocket_Destroy(receiver);
    close(sender_fd);
    printf("ok udp socket\n");
}

static void test_udp_server(void) {
    UDPServerHandle *server = UDPServer_create();
    check(server != NULL, "UDPServer_create");
    UDPServer_bind_port(server, 0, on_socket_error);
    UDPServer_set_broadcast(server, on_socket_error);
    UDPServer_destroy(server);
    printf("ok udp server\n");
}

static void test_motion(void) {
    RobotCmd command;
    memset(&command, 0, sizeof command);
    RobotData state;
    memset(&state, 0, sizeof state);
    state.imu.timestamp = 1;

    getInitData(state.joint_data, 0.0);
    preStandUp(&command, 0.0, &state);
    check(command.joint_cmd[0].kp == 60.0f, "preStandUp kp");
    check(command.joint_cmd[0].kd == 0.7f, "preStandUp kd");
    check(near_value(command.joint_cmd[0].position, 0.0, 1e-6),
          "preStandUp start position");

    standUp(&command, 10.0, &state);
    check(command.joint_cmd[0].kp == 80.0f, "standUp kp");
    check(near_value(command.joint_cmd[1].position, -42.0 * kDegree2Radian,
                     1e-5),
          "standUp pitch");

    double position = 0, next = 0, next2 = 0;
    cubicSpline(0, 0, 1, 0, 1.0, 0.001, 1.0, &position, &next, &next2);
    check(near_value(position, 1.0, 1e-9), "cubicSpline endpoint");

    double initial[3] = {0, 0, 0};
    double final[3] = {0.1, 0.2, 0.3};
    swingToAngle(initial, final, 1.0, 0.0, 0.001, 0, &command, &state);
    check(command.joint_cmd[0].kp == 60.0f, "swingToAngle kp");
    check(near_value(command.joint_cmd[0].position, 0.0, 1e-6),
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
