#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "unistd.h"

#include "ohos_init.h"
#include "cmsis_os2.h"
#include "wifi_device.h"

static volatile int g_scanDone = 0;
static volatile int g_scanSize = 0;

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

static void PrintScanList(void)
{
    WifiErrorCode ret;

    ret = EnableWifi();
    printf("[SCAN] EnableWifi: %d\r\n", ret);

    ret = RegisterWifiEvent(&g_wifiEventListener);
    printf("[SCAN] RegisterWifiEvent: %d\r\n", ret);

    for (int round = 1; round <= 3; round++) {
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
            continue;
        }

        unsigned int size = WIFI_SCAN_HOTSPOT_LIMIT;
        WifiScanInfo* info = malloc(sizeof(WifiScanInfo) * WIFI_SCAN_HOTSPOT_LIMIT);
        if (info == NULL) {
            printf("[SCAN] malloc failed\r\n");
            return;
        }

        memset(info, 0, sizeof(WifiScanInfo) * WIFI_SCAN_HOTSPOT_LIMIT);
        ret = GetScanInfoList(info, &size);
        printf("[SCAN] GetScanInfoList: %d, count=%u\r\n", ret, size);

        for (unsigned int i = 0; i < size; i++) {
            printf("[SCAN] %02u  ssid=%s  rssi=%d  freq=%dMHz  secure=%d\r\n",
                i + 1,
                info[i].ssid,
                info[i].rssi,
                info[i].frequency,
                info[i].securityType);
        }

        free(info);
        sleep(2);
    }

    printf("[SCAN] finished\r\n");
}

static void WifiScanTask(void)
{
    printf("[APP] wifi_scan_demo start\r\n");
    PrintScanList();

    while (1) {
        sleep(10);
    }
}

static void WifiScanDemoEntry(void)
{
    osThreadAttr_t attr = {0};

    attr.name = "wifi_scan_demo";
    attr.stack_size = 8192;
    attr.priority = osPriorityNormal;

    if (osThreadNew((osThreadFunc_t)WifiScanTask, NULL, &attr) == NULL) {
        printf("[APP] create task failed\r\n");
    }
}

SYS_RUN(WifiScanDemoEntry);

