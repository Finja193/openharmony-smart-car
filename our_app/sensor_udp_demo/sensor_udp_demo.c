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
#include "iot_i2c.h"
#include "ssd1306.h"

#include "wifi_connecter.h"
#include "net_params.h"
#include "aht20.h"
#include "bmp280.h"

#include "lwip/sockets.h"
#include "lwip/inet.h"

#define I2C_ID        0
#define I2C_BAUDRATE  (100 * 1000)
#define GPIO13        13
#define GPIO14        14
#define FUNC_SDA      6
#define FUNC_SCL      6

#define USE_OLED      1

static void fmt_f1(char *buf, int size, float value)
{
    const char *sign = "";
    if (value < 0.0f) {
        sign = "-";
        value = -value;
    }
    long scaled = (long)(value * 10.0f + 0.5f);
    snprintf(buf, size, "%s%ld.%ld", sign, scaled / 10, scaled % 10);
}

static void i2c_probe_known(void)
{
    unsigned char addrs[] = {0x38, 0x3C};
    const char *names[] = {"AHT20", "OLED "};
    for (int i = 0; i < 2; i++) {
        unsigned char addr8 = (unsigned char)(addrs[i] << 1);
        unsigned char buf = 0;
        unsigned int ret = IoTI2cRead(I2C_ID, addr8, &buf, 1);
        printf("[I2C] %s (0x%02X): %s\r\n", names[i], addrs[i],
            (ret == 0) ? "ACK" : "no-ack");
    }
}

static void i2c_init(void)
{
    hi_io_set_func(GPIO13, FUNC_SDA);
    hi_io_set_func(GPIO14, FUNC_SCL);
    unsigned int ret = IoTI2cInit(I2C_ID, I2C_BAUDRATE);
    if (ret != 0) {
        printf("[I2C] init failed: 0x%x\r\n", ret);
        return;
    }
    usleep(20 * 1000);
    printf("[I2C] init ok (id=%d, %dHz)\r\n", I2C_ID, I2C_BAUDRATE);
}

#if USE_OLED
static void oled_init(void)
{
    ssd1306_Init();
    ssd1306_Fill(Black);
    printf("[OLED] init ok\r\n");
}

static void oled_show(const char *l1, const char *l2, const char *l3)
{
    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_DrawString(l1, Font_11x18, White);
    ssd1306_SetCursor(0, 22);
    ssd1306_DrawString(l2, Font_7x10, White);
    ssd1306_SetCursor(0, 38);
    ssd1306_DrawString(l3, Font_7x10, White);
    ssd1306_UpdateScreen();
}
#else
static void oled_init(void) {}
static void oled_show(const char *l1, const char *l2, const char *l3) {}
#endif

static int send_udp(int fd, unsigned int seq,
                    const char *tbuf, const char *hbuf, const char *pbuf)
{
    char msg[192] = {0};
    snprintf(msg, sizeof(msg),
        "{\"type\":\"sensor\",\"seq\":%u,\"temp\":%s,\"humi\":%s,\"press\":%s}",
        seq, tbuf, hbuf, pbuf);

    struct sockaddr_in target = {0};
    target.sin_family = AF_INET;
    target.sin_port = htons(PARAM_UDP_PORT);
    target.sin_addr.s_addr = inet_addr(PARAM_UDP_TARGET);

    int ret = sendto(fd, msg, strlen(msg), 0,
        (struct sockaddr *)&target, sizeof(target));
    if (ret < 0) {
        printf("[UDP] sendto failed, errno=%d, err=%s\r\n", errno, strerror(errno));
    } else {
        printf("[UDP] sent: %s\r\n", msg);
    }
    return ret;
}

static void read_sensors(float *temp, float *humi, float *press)
{
    *temp = -999.0f;
    *humi = -999.0f;
    *press = -999.0f;
    if (aht20_read(temp, humi) != 0) {
        *temp = -999.0f;
        *humi = -999.0f;
    }
    float t2 = -999.0f;
    if (bmp280_read(&t2, press) != 0) {
        *press = -999.0f;
    }
}

static void sensor_task(void)
{
    printf("[APP] sensor_udp_demo start (AHT20+BMP280)\r\n");

    i2c_init();
    i2c_probe_known();
    oled_init();

    oled_show("Sensor Demo", "AHT20", "WiFi...");

    int aht_ok = (aht20_init() == 0);
    int bmp_ok = (bmp280_init() == 0);
    printf("[APP] AHT20 init=%s, BMP280 init=%s\r\n",
           aht_ok ? "ok" : "FAIL", bmp_ok ? "ok" : "FAIL");

    WifiDeviceConfig apConfig = {0};
    strcpy_s(apConfig.ssid, sizeof(apConfig.ssid), PARAM_HOTSPOT_SSID);
    strcpy_s(apConfig.preSharedKey, sizeof(apConfig.preSharedKey), PARAM_HOTSPOT_PSK);
    apConfig.securityType = PARAM_HOTSPOT_TYPE;

    printf("[APP] connect ssid=%s\r\n", PARAM_HOTSPOT_SSID);
    int netId = ConnectToHotspot(&apConfig);
    if (netId < 0) {
        printf("[APP] wifi connect failed, serial-only mode\r\n");
        oled_show("WiFi Failed", "Serial only", "");
        unsigned int seq = 0;
        while (1) {
            seq++;
            float temp, humi, press;
            read_sensors(&temp, &humi, &press);
            char tbuf[16], hbuf[16], pbuf[16];
            fmt_f1(tbuf, sizeof(tbuf), temp);
            fmt_f1(hbuf, sizeof(hbuf), humi);
            fmt_f1(pbuf, sizeof(pbuf), press);
            printf("[SAMPLE] seq=%u temp=%s humi=%s press=%s\r\n", seq, tbuf, hbuf, pbuf);
            char l2[24];
            snprintf(l2, sizeof(l2), "T:%s H:%s", tbuf, hbuf);
            oled_show("No WiFi", l2, "");
            sleep(1);
        }
    }

    printf("[APP] wifi connected, netId=%d\r\n", netId);
    oled_show("WiFi OK", "UDP ready", "");

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        printf("[APP] udp socket failed, errno=%d\r\n", errno);
        oled_show("WiFi OK", "UDP failed", "");
    } else {
        printf("[APP] udp ready, target=%s:%d\r\n", PARAM_UDP_TARGET, PARAM_UDP_PORT);
    }

    unsigned int seq = 0;
    while (1) {
        seq++;
        float temp, humi, press;
        read_sensors(&temp, &humi, &press);

        char tbuf[16], hbuf[16], pbuf[16];
        fmt_f1(tbuf, sizeof(tbuf), temp);
        fmt_f1(hbuf, sizeof(hbuf), humi);
        fmt_f1(pbuf, sizeof(pbuf), press);

        printf("[SAMPLE] seq=%u temp=%s humi=%s press=%s\r\n", seq, tbuf, hbuf, pbuf);

        if (fd >= 0) {
            send_udp(fd, seq, tbuf, hbuf, pbuf);
        }

        char l2[24], l3[24];
        snprintf(l2, sizeof(l2), "T:%sC", tbuf);
        snprintf(l3, sizeof(l3), "H:%s%% P:%s", hbuf, pbuf);
        oled_show("Sensor", l2, l3);

        sleep(1);
    }
}

static void sensor_udp_demo_entry(void)
{
    osThreadAttr_t attr = {0};
    attr.name = "sensor_udp";
    attr.stack_size = 12288;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)sensor_task, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(sensor_udp_demo_entry);
