#ifndef NET_PARAMS_H
#define NET_PARAMS_H

// ================= 注意：编译前请改成你自己的参数 =================
// 下面两个是占位符，不是真实密码。
// 请把 "YOUR_WIFI_SSID" 改成你自己的 2.4G Wi-Fi 名称，
// 把 "YOUR_WIFI_PASSWORD" 改成你的 Wi-Fi 密码，否则板子连不上网。
// =================================================================

// 热点名称（2.4G Wi-Fi）
#define PARAM_HOTSPOT_SSID "YOUR_WIFI_SSID"

// 热点密码（改成你自己的密码）
#define PARAM_HOTSPOT_PSK  "YOUR_WIFI_PASSWORD"

#define PARAM_HOTSPOT_TYPE WIFI_SEC_TYPE_PSK

// UDP 目标地址：接收数据的电脑 IP（改成你电脑的 WLAN IP）
// 如果电脑 IP 变了，改这里
#define PARAM_UDP_TARGET   "192.168.1.18"
#define PARAM_UDP_PORT     8888

#endif
