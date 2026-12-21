#include <stdio.h>
#include <string.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"
#include "wifi_connecter.h"
#include "net_params.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

static int UdpInit(void)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        printf("[UDP] socket failed\r\n");
        return -1;
    }

    printf("[UDP] ready, target port=%d\r\n", PARAM_UDP_PORT);
    return fd;
}

static void UdpSendHello(int fd, unsigned int seq)
{
    char msg[160] = {0};
    snprintf(msg, sizeof(msg),
        "{\"type\":\"wifi_udp_demo\",\"seq\":%u,\"msg\":\"hello from our car\"}",
        seq);

    struct sockaddr_in target = {0};
    target.sin_family = AF_INET;
    target.sin_port = htons(PARAM_UDP_PORT);
    target.sin_addr.s_addr = inet_addr("255.255.255.255");

    int ret = sendto(fd, msg, strlen(msg), 0,
        (struct sockaddr*)&target, sizeof(target));
    if (ret < 0) {
        printf("[UDP] send failed, seq=%u\r\n", seq);
    } else {
        printf("[UDP] sent, seq=%u\r\n", seq);
    }
}

static void WifiUdpTask(void)
{
    printf("[APP] wifi_udp_demo start\r\n");

    WifiDeviceConfig apConfig = {0};
    strcpy_s(apConfig.ssid, sizeof(apConfig.ssid), PARAM_HOTSPOT_SSID);
    strcpy_s(apConfig.preSharedKey, sizeof(apConfig.preSharedKey), PARAM_HOTSPOT_PSK);
    apConfig.securityType = PARAM_HOTSPOT_TYPE;

    int netId = ConnectToHotspot(&apConfig);
    if (netId < 0) {
        printf("[APP] wifi failed, keep serial only\r\n");
        return;
    }

    int fd = UdpInit();
    if (fd < 0) {
        printf("[APP] udp init failed\r\n");
        return;
    }

    unsigned int seq = 0;
    while (1) {
        seq++;
        printf("[APP] hello, our car\r\n");
        UdpSendHello(fd, seq);
        sleep(1);
    }
}

static void WifiUdpDemoEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "wifi_udp_demo";
    attr.stack_size = 8192;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)WifiUdpTask, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(WifiUdpDemoEntry);
