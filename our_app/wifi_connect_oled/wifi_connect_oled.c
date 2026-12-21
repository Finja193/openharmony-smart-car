#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"

#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"
#include "iot_i2c.h"
#include "ssd1306.h"

#include "wifi_connecter.h"
#include "net_params.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#define OLED_I2C_BAUDRATE (400 * 1000)
#define GPIO13 13
#define GPIO14 14
#define FUNC_SDA 6
#define FUNC_SCL 6

static void OledShowStatus(char *line1, char *line2, char *line3)
{
    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_DrawString(line1, Font_11x18, White);

    ssd1306_SetCursor(0, 22);
    ssd1306_DrawString(line2, Font_7x10, White);

    ssd1306_SetCursor(0, 38);
    ssd1306_DrawString(line3, Font_7x10, White);

    ssd1306_UpdateScreen();
}

static int OledInit(void)
{
    hi_io_set_func(GPIO13, FUNC_SDA);
    hi_io_set_func(GPIO14, FUNC_SCL);
    unsigned int ret = IoTI2cInit(0, OLED_I2C_BAUDRATE);
    if (ret != 0) {
        printf("[OLED] I2C init failed: 0x%x\r\n", ret);
        return -1;
    }

    usleep(20 * 1000);
    ssd1306_Init();
    ssd1306_Fill(Black);
    return 0;
}

static int SendUdp(int fd, const char *targetIp, unsigned int seq)
{
    char msg[160] = {0};
    snprintf(msg, sizeof(msg),
        "{\"type\":\"wifi_connect_oled\",\"seq\":%u,\"msg\":\"hello from our car\"}",
        seq);

    struct sockaddr_in target = {0};
    target.sin_family = AF_INET;
    target.sin_port = htons(PARAM_UDP_PORT);
    target.sin_addr.s_addr = inet_addr(targetIp);

    int ret = sendto(fd, msg, strlen(msg), 0,
        (struct sockaddr*)&target, sizeof(target));
    if (ret < 0) {
        printf("[UDP] sendto failed, target=%s, seq=%u, errno=%d, err=%s\r\n",
            targetIp, seq, errno, strerror(errno));
    } else {
        printf("[UDP] sent, target=%s, seq=%u\r\n", targetIp, seq);
    }
    return ret;
}

static void WifiConnectOledTask(void)
{
    printf("[APP] wifi_connect_oled start\r\n");

    if (OledInit() != 0) {
        printf("[APP] OLED init failed\r\n");
        return;
    }

    OledShowStatus("Our Car", "OLED OK", "WiFi connecting...");
    sleep(1);

    WifiDeviceConfig apConfig = {0};
    strcpy_s(apConfig.ssid, sizeof(apConfig.ssid), PARAM_HOTSPOT_SSID);
    strcpy_s(apConfig.preSharedKey, sizeof(apConfig.preSharedKey), PARAM_HOTSPOT_PSK);
    apConfig.securityType = PARAM_HOTSPOT_TYPE;

    printf("[APP] connect ssid=%s\r\n", PARAM_HOTSPOT_SSID);
    int netId = ConnectToHotspot(&apConfig);
    if (netId < 0) {
        printf("[APP] wifi connect failed\r\n");
        OledShowStatus("WiFi Failed", "Check AP", "Serial only");
        while (1) {
            sleep(10);
        }
    }

    printf("[APP] wifi connected, netId=%d\r\n", netId);
    OledShowStatus("WiFi OK", "Getting IP...", "");

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        printf("[APP] udp socket failed, errno=%d\r\n", errno);
        OledShowStatus("WiFi OK", "UDP Failed", "");
    } else {
        int opt = 1;
        int setRet = setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt));
        printf("[APP] SO_BROADCAST setsockopt=%d, errno=%d\r\n", setRet, errno);

        printf("[APP] udp ready, target=%s:%d\r\n", PARAM_UDP_TARGET, PARAM_UDP_PORT);
    }

    unsigned int seq = 0;
    while (1) {
        seq++;
        printf("[APP] hello from our car, seq=%u\r\n", seq);

        if (fd >= 0) {
            SendUdp(fd, PARAM_UDP_TARGET, seq);
            
        }

        char line3[24] = {0};
        snprintf(line3, sizeof(line3), "seq=%u", seq);
        OledShowStatus("WiFi OK", "UDP", line3);

        sleep(1);
    }
}

static void WifiConnectOledEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "wifi_connect_oled";
    attr.stack_size = 12288;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)WifiConnectOledTask, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(WifiConnectOledEntry);

