#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <unistd.h>

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#include "robot.h"
#include "wifi_connecter.h"
#include "net_params.h"

#define RECV_BUF_SIZE 128

static void HandleCommand(const char *cmd)
{
    if (cmd == NULL || cmd[0] == '\0') {
        return;
    }

    char c = cmd[0];
    switch (c) {
        case '0':
            car_stop();
            printf("[CMD] recv '0' -> STOP\r\n");
            break;
        case '1':
            car_forward();
            printf("[CMD] recv '1' -> FORWARD\r\n");
            break;
        case '2':
            car_backward();
            printf("[CMD] recv '2' -> BACKWARD\r\n");
            break;
        case '3':
            car_left();
            printf("[CMD] recv '3' -> LEFT\r\n");
            break;
        case '4':
            car_right();
            printf("[CMD] recv '4' -> RIGHT\r\n");
            break;
        case 'q':
        case 'Q':
            car_stop();
            printf("[CMD] recv 'q' -> STOP (quit)\r\n");
            break;
        default:
            printf("[CMD] unknown command '%c'\r\n", c);
            break;
    }
}

static void HandleClient(int connfd)
{
    char buf[RECV_BUF_SIZE] = {0};

    while (1) {
        memset(buf, 0, sizeof(buf));
        ssize_t recvLen = recv(connfd, buf, sizeof(buf) - 1, 0);
        if (recvLen < 0) {
            printf("[TCP] recv error, errno=%d, stop car\r\n", errno);
            car_stop();
            break;
        } else if (recvLen == 0) {
            printf("[TCP] client disconnected, stop car\r\n");
            car_stop();
            break;
        }

        buf[recvLen] = '\0';
        printf("[TCP] recv: %s\r\n", buf);
        HandleCommand(buf);
    }

    close(connfd);
}

static void MotorTcpTask(void)
{
    printf("[MOTOR] motor_tcp_demo start\r\n");

    // safety: wheels stopped at boot
    car_stop();

    WifiDeviceConfig apConfig = {0};
    strcpy_s(apConfig.ssid, sizeof(apConfig.ssid), PARAM_HOTSPOT_SSID);
    strcpy_s(apConfig.preSharedKey, sizeof(apConfig.preSharedKey), PARAM_HOTSPOT_PSK);
    apConfig.securityType = PARAM_HOTSPOT_TYPE;

    printf("[MOTOR] connecting wifi ssid=%s\r\n", PARAM_HOTSPOT_SSID);
    int netId = ConnectToHotspot(&apConfig);
    while (netId < 0) {
        printf("[MOTOR] wifi connect failed, retry in 5s\r\n");
        sleep(5);
        netId = ConnectToHotspot(&apConfig);
    }
    printf("[MOTOR] wifi ok, netId=%d\r\n", netId);

    int serverfd = socket(AF_INET, SOCK_STREAM, 0);
    if (serverfd < 0) {
        printf("[TCP] socket failed, errno=%d\r\n", errno);
        return;
    }

    struct sockaddr_in serverAddr = {0};
    serverAddr.sin_family = AF_INET;
    serverAddr.sin_port = htons(PARAM_TCP_PORT);
    serverAddr.sin_addr.s_addr = htonl(INADDR_ANY);

    int opt = 1;
    setsockopt(serverfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    if (bind(serverfd, (struct sockaddr *)&serverAddr, sizeof(serverAddr)) < 0) {
        printf("[TCP] bind failed, errno=%d\r\n", errno);
        close(serverfd);
        return;
    }

    if (listen(serverfd, 1) < 0) {
        printf("[TCP] listen failed, errno=%d\r\n", errno);
        close(serverfd);
        return;
    }

    printf("[TCP] server listening on port %d\r\n", PARAM_TCP_PORT);

    while (1) {
        struct sockaddr_in clientAddr = {0};
        socklen_t clientAddrLen = sizeof(clientAddr);
        int connfd = accept(serverfd, (struct sockaddr *)&clientAddr, &clientAddrLen);
        if (connfd < 0) {
            printf("[TCP] accept failed, errno=%d\r\n", errno);
            sleep(1);
            continue;
        }
        printf("[TCP] client connected: %s:%d\r\n",
            inet_ntoa(clientAddr.sin_addr), ntohs(clientAddr.sin_port));

        HandleClient(connfd);

        printf("[TCP] client session ended, back to accept\r\n");
    }
}

static void MotorTcpEntry(void)
{
    osThreadAttr_t attr = {0};
    attr.name = "motor_tcp_demo";
    attr.stack_size = 12288;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)MotorTcpTask, NULL, &attr) == NULL) {
        printf("[MOTOR] create task failed\r\n");
    }
}

SYS_RUN(MotorTcpEntry);
