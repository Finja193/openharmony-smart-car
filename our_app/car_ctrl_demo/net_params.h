#ifndef NET_PARAMS_H
#define NET_PARAMS_H

// Wi-Fi / UDP / TCP 参数
// 注意：仓库里只放占位符；真实 Wi-Fi 凭据只在编译虚拟机本地填写，不提交。

#define PARAM_HOTSPOT_SSID  "YOUR_WIFI_SSID"
#define PARAM_HOTSPOT_PSK   "YOUR_WIFI_PASSWORD"
#define PARAM_HOTSPOT_TYPE  1  // 1=WPA2 PSK

// UDP 遥测目标（RK3568 App 监听端口）
#define PARAM_UDP_TARGET    "192.168.1.202"
#define PARAM_UDP_PORT      8888

// TCP 车控服务端口（RK3568 App 主动连接小车）
#define PARAM_TCP_PORT      5678

#endif
