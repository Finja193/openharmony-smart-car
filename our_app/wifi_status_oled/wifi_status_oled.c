#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"

#include "iot_gpio.h"
#include "hi_io.h"
#include "hi_time.h"
#include "iot_i2c.h"
#include "ssd1306.h"

#define OLED_I2C_BAUDRATE (400 * 1000)
#define GPIO13 13
#define GPIO14 14
#define FUNC_SDA 6
#define FUNC_SCL 6
#define TARGET_SSID "YOUR_WIFI_SSID"
#define SCAN_ROUNDS 5
#define SCAN_SETTLE_MS 700
#define SCAN_RETRY 5
#define SCAN_RETRY_MS 400

static volatile int g_scanDone = 0;
static volatile int g_scanSize = 0;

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

static void OnWifiScanStateChanged(int state, int size)
{
    printf("[SCAN] scan state=%X, size=%d\r\n", state, size);
    if (size >= 0) {
        g_scanSize = size;
        g_scanDone = 1;
    }
}

static void OnWifiConnectionChanged(int state, WifiLinkedInfo* info)
{
    (void)state;
    (void)info;
}

static WifiEvent g_wifiEventListener = {
    .OnWifiConnectionChanged = OnWifiConnectionChanged,
    .OnWifiScanStateChanged = OnWifiScanStateChanged
};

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

static void PrintScanList(WifiScanInfo *info, unsigned int size)
{
    for (unsigned int i = 0; i < size; i++) {
        printf("[SCAN] %02u  ssid=%s  rssi=%d  freq=%dMHz  secure=%d\r\n",
            i + 1,
            info[i].ssid,
            info[i].rssi,
            info[i].frequency,
            info[i].securityType);
    }
}

static int ReadScanListWithRetry(WifiScanInfo *info, unsigned int *size, int *foundTarget)
{
    for (int tryIdx = 1; tryIdx <= SCAN_RETRY; tryIdx++) {
        unsigned int localSize = WIFI_SCAN_HOTSPOT_LIMIT;
        memset(info, 0, sizeof(WifiScanInfo) * WIFI_SCAN_HOTSPOT_LIMIT);

        WifiErrorCode getRet = GetScanInfoList(info, &localSize);
        printf("[SCAN] try %d: GetScanInfoList: %d, count=%u\r\n",
            tryIdx, getRet, localSize);

        *size = localSize;
        if (getRet != WIFI_SUCCESS) {
            usleep(SCAN_RETRY_MS * 1000);
            continue;
        }

        if (localSize == 0) {
            usleep(SCAN_RETRY_MS * 1000);
            continue;
        }

        PrintScanList(info, localSize);

        *foundTarget = 0;
        for (unsigned int i = 0; i < localSize; i++) {
            if (strcmp(info[i].ssid, TARGET_SSID) == 0) {
                *foundTarget = 1;
                break;
            }
        }
        return 1;
    }

    return 0;
}

static void WifiScanTask(void)
{
    printf("[APP] wifi_status_oled start\r\n");

    if (OledInit() != 0) {
        printf("[APP] OLED init failed\r\n");
        return;
    }

    OledShowStatus("Our Car", "OLED OK", "Scanning...");
    sleep(1);

    WifiErrorCode ret = EnableWifi();
    printf("[SCAN] EnableWifi: %d\r\n", ret);

    ret = RegisterWifiEvent(&g_wifiEventListener);
    printf("[SCAN] RegisterWifiEvent: %d\r\n", ret);

    for (int round = 1; round <= SCAN_ROUNDS; round++) {
        char line1[24] = {0};
        char line2[24] = {0};
        char line3[24] = {0};

        snprintf(line1, sizeof(line1), "Scan round %d", round);
        OledShowStatus(line1, "Scanning...", "");

        g_scanDone = 0;
        g_scanSize = 0;

        printf("[SCAN] round %d start\r\n", round);
        ret = Scan();
        printf("[SCAN] Scan: %d\r\n", ret);

        int waitMs = 0;
        while (!g_scanDone && waitMs < 15000) {
            osDelay(10);
            waitMs += 100;
        }

        if (!g_scanDone) {
            printf("[SCAN] round %d timeout\r\n", round);
            OledShowStatus("Scan Timeout", "No result", "Check WiFi");
            sleep(3);
            continue;
        }

        printf("[SCAN] callback size=%d, settle %dms\r\n", g_scanSize, SCAN_SETTLE_MS);
        usleep(SCAN_SETTLE_MS * 1000);

        WifiScanInfo *info = malloc(sizeof(WifiScanInfo) * WIFI_SCAN_HOTSPOT_LIMIT);
        if (info == NULL) {
            printf("[SCAN] malloc failed\r\n");
            return;
        }

        unsigned int size = 0;
        int foundTarget = 0;
        int gotList = ReadScanListWithRetry(info, &size, &foundTarget);

        if (!gotList) {
            printf("[SCAN] round %d: list empty after retries\r\n", round);
            OledShowStatus("Scanned", "AP count=0", "No result");
            free(info);
            sleep(3);
            continue;
        }

        if (foundTarget) {
            snprintf(line2, sizeof(line2), "%s", TARGET_SSID);
            for (unsigned int i = 0; i < size; i++) {
                if (strcmp(info[i].ssid, TARGET_SSID) == 0) {
                    snprintf(line3, sizeof(line3), "rssi=%d", info[i].rssi);
                    break;
                }
            }
            OledShowStatus("WiFi Found", line2, line3);
            printf("[SCAN] %s found, AP count=%u\r\n", TARGET_SSID, size);
        } else {
            snprintf(line2, sizeof(line2), "AP count=%u", size);
            OledShowStatus("Scanned", line2, "No YOUR_WIFI_SSID");
            printf("[SCAN] %s not found, AP count=%u\r\n", TARGET_SSID, size);
        }

        free(info);
        sleep(3);
    }

    OledShowStatus("Scan Finished", "Next:", "WiFi connect");
    sleep(5);

    while (1) {
        sleep(10);
    }
}

static void WifiStatusOledEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "wifi_status_oled";
    attr.stack_size = 12288;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)WifiScanTask, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(WifiStatusOledEntry);

