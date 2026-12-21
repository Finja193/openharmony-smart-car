# OpenHarmony 智能小车

基于 HiSpark-Pegasus / Hi3861V100 的 OpenHarmony 智能小车项目。

## 环境

- 系统：OpenHarmony 1.1.5 LTS
- 目标板：HiSpark-Pegasus / Hi3861V100
- 编译产品：wifiiot_hispark_pegasus@hisilicon
- 编译环境：Ubuntu 20.04/22.04/24.04，或 VMware Ubuntu
- 烧录工具：HiBurn
- 串口：COM3，波特率 115200

## 仓库结构

```text
firmware/   编译好的 .bin 固件
our_app/    我们自己写的 OpenHarmony 应用代码
tools/      电脑端 UDP 接收工具
docs/       交接文档和工作日志
scripts/    编译辅助脚本
```

## 快速使用

如果你只想烧录，不需要重新编译：

1. 打开 HiBurn。
2. 选择 COM3。
3. 波特率 115200。
4. 选择 firmware/ 里的 .bin 文件。
5. 点 Connect，马上按板子复位。
6. 等 Execution Successful。
7. Disconnect，关闭 HiBurn。
8. 复位小车。

## 当前固件

| 固件 | 作用 |
|---|---|
| Hi3861_wifiiot_app_allinone_wifi_connect_v3.bin | Wi-Fi 连接 + UDP 日志 |
| Hi3861_wifiiot_app_allinone_sensor.bin | SHT40/BH1750 传感器 + UDP |
| Hi3861_wifiiot_app_allinone_motor.bin | TCP 电机控制 |
| Hi3861_wifiiot_app_allinone_sensor_diag_v2.bin | I2C 和红外诊断 |

## 重新编译

1. 下载 OpenHarmony 1.1.5 LTS 源码。
2. 把 our_app/ 里的某个应用复制到源码树：

```text
applications/sample/wifi-iot/app/
```

3. 修改 applications/sample/wifi-iot/app/BUILD.gn，只保留你的应用。
4. 执行：

```bash
python3 build.py -p wifiiot_hispark_pegasus@hisilicon -c gcc
```

5. 固件在：

```text
out/hispark_pegasus/wifiiot_hispark_pegasus/Hi3861_wifiiot_app_allinone.bin
```

## 修改 Wi-Fi

打开对应应用目录里的 net_params.h：

```c
#define PARAM_HOTSPOT_SSID "YOUR_WIFI_SSID"
#define PARAM_HOTSPOT_PSK  "YOUR_WIFI_PASSWORD"
```

改成你自己的 Wi-Fi 名称和密码，然后重新编译。

## UDP 接收

电脑端运行：

```bash
python tools/udp_listen.py
```

默认监听 8888 端口。

## 已知问题

- SHT40 和 BH1750 在当前硬件上 I2C no-ack，需要检查接线。
- OLED 0x3C 正常。
- 红外传感器 GPIO11/GPIO12 正常。
