#include "wifi_device.h"
#include "cmsis_os2.h"

#include "lwip/netifapi.h"
#include "lwip/api_shell.h"

#define IDX_0          0
#define IDX_1          1
#define IDX_2          2
#define IDX_3          3
#define IDX_4          4
#define IDX_5          5
#define DELAY_TICKS_10     (10)
#define DELAY_TICKS_100    (100)

static void PrintLinkedInfo(WifiLinkedInfo* info)
{
    if (!info) return;

    static char macAddress[32] = {0};
    unsigned char* mac = info->bssid;
    snprintf(macAddress, sizeof(macAddress), "%02X:%02X:%02X:%02X:%02X:%02X",
        mac[IDX_0], mac[IDX_1], mac[IDX_2], mac[IDX_3], mac[IDX_4], mac[IDX_5]);
    printf("bssid: %s, rssi: %d, connState: %d, reason: %d, ssid: %s\r\n",
        macAddress, info->rssi, info->connState, info->disconnectedReason, info->ssid);
}

static volatile int g_connected = 0;

static void OnWifiConnectionChanged(int state, WifiLinkedInfo* info)
{
    if (!info) return;

    printf("[WIFI] state changed, state=%d\r\n", state);
    PrintLinkedInfo(info);

    if (state == WIFI_STATE_AVALIABLE) {
        g_connected = 1;
    } else {
        g_connected = 0;
    }
}

static void OnWifiScanStateChanged(int state, int size)
{
    printf("[WIFI] scan state=%X, size=%d\r\n", state, size);
}

static WifiEvent g_defaultWifiEventListener = {
    .OnWifiConnectionChanged = OnWifiConnectionChanged,
    .OnWifiScanStateChanged = OnWifiScanStateChanged
};

static struct netif* g_iface = NULL;

int ConnectToHotspot(WifiDeviceConfig* apConfig)
{
    WifiErrorCode errCode;
    int netId = -1;

    errCode = RegisterWifiEvent(&g_defaultWifiEventListener);
    printf("[WIFI] RegisterWifiEvent: %d\r\n", errCode);

    errCode = EnableWifi();
    printf("[WIFI] EnableWifi: %d\r\n", errCode);

    errCode = AddDeviceConfig(apConfig, &netId);
    printf("[WIFI] AddDeviceConfig: %d, netId=%d\r\n", errCode, netId);

    g_connected = 0;
    errCode = ConnectTo(netId);
    printf("[WIFI] ConnectTo(%d): %d\r\n", netId, errCode);

    int waitMs = 0;
    while (!g_connected) {
        osDelay(DELAY_TICKS_10);
        waitMs += 100;
        if (waitMs >= 20000) {
            printf("[WIFI] connect timeout\r\n");
            return -1;
        }
    }

    printf("[WIFI] connected\r\n");

    g_iface = netifapi_netif_find("wlan0");
    if (g_iface == NULL) {
        printf("[WIFI] wlan0 not found\r\n");
        return -1;
    }

    err_t ret = netifapi_dhcp_start(g_iface);
    printf("[WIFI] dhcp_start: %d\r\n", ret);

    osDelay(DELAY_TICKS_100);

    ip4_addr_t ip = {0};
    ip4_addr_t netmask = {0};
    ip4_addr_t gw = {0};
    ret = netifapi_netif_get_addr(g_iface, &ip, &netmask, &gw);
    if (ret == ERR_OK) {
        printf("[WIFI] IP = %s\r\n", ip4addr_ntoa(&ip));
        printf("[WIFI] netmask = %s\r\n", ip4addr_ntoa(&netmask));
        printf("[WIFI] gateway = %s\r\n", ip4addr_ntoa(&gw));
    } else {
        printf("[WIFI] get address failed: %d\r\n", ret);
    }

    return netId;
}

void DisconnectWithHotspot(int netId)
{
    if (g_iface) {
        err_t ret = netifapi_dhcp_stop(g_iface);
        printf("[WIFI] dhcp_stop: %d\r\n", ret);
    }

    WifiErrorCode errCode = Disconnect();
    printf("[WIFI] Disconnect: %d\r\n", errCode);

    errCode = UnRegisterWifiEvent(&g_defaultWifiEventListener);
    printf("[WIFI] UnRegisterWifiEvent: %d\r\n", errCode);

    RemoveDevice(netId);
    printf("[WIFI] RemoveDevice: %d\r\n", errCode);

    errCode = DisableWifi();
    printf("[WIFI] DisableWifi: %d\r\n", errCode);
}
