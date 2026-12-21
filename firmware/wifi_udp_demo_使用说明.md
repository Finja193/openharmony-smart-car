# Wi-Fi + UDP 日志程序使用说明

## 固件文件

```text
Z:\OpenHarmony\firmware\Hi3861_wifiiot_app_allinone_wifi_udp.bin
```

大小：998916 字节  
SHA-256：6BC34E254F52623849D446D8C6AA2AA16EF5B1469D03D1C52B5C0BF09C0A1627

## 使用前必改

打开：

```text
Z:\OpenHarmony\our_app\wifi_udp_demo\net_params.h
```

把这两个改成你自己的 Wi-Fi：

```c
#define PARAM_HOTSPOT_SSID "your-wifi-name"
#define PARAM_HOTSPOT_PSK  "your-wifi-password"
```

改完后重新编译：

```bash
bash /mnt/z/OpenHarmony/run_build.sh
```

## 烧录

1. 关闭 MobaXterm。
2. 打开 HiBurn。
3. 选择 COM3，波特率 115200。
4. 选择 `Hi3861_wifiiot_app_allinone_wifi_udp.bin`。
5. Connect 后按复位。
6. 烧录完成后 Disconnect，再关闭 HiBurn。

## 验证

### 1. 串口

MobaXterm 打开 COM3，115200。

期望看到：

```text
[APP] wifi_udp_demo start
[WIFI] connected
[WIFI] IP = 192.168.x.x
[UDP] ready, target port=8888
[UDP] sent, seq=1
[UDP] sent, seq=2
```

### 2. 电脑接收 UDP

在 Windows PowerShell 运行：

```powershell
python Z:\OpenHarmony\tools\udp_listen.py
```

期望看到：

```text
UDP listening on 0.0.0.0:8888 ...
#001 from 192.168.x.x  {"type":"wifi_udp_demo","seq":1,"msg":"hello from our car"}
```

## 注意

- 电脑和小车必须连同一个 Wi-Fi。
- 如果手机热点开了 AP 隔离，UDP 可能收不到。
- 如果 UDP 收不到，先看串口里 `[WIFI] IP` 是否正常。
