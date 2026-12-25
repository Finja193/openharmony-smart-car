# OpenHarmony 智能小车

基于 HiSpark-Pegasus / Hi3861V100 和 RK3568 的 OpenHarmony 智能小车项目。

## Hi3861 端环境

- 系统：OpenHarmony 1.1.5 LTS
- 目标板：HiSpark-Pegasus / Hi3861V100
- 编译产品：wifiiot_hispark_pegasus@hisilicon
- 编译环境：Ubuntu 20.04/22.04/24.04，或 VMware Ubuntu
- 烧录工具：HiBurn
- 串口：COM3，波特率 115200

## 仓库结构

```text
firmware/   编译好的 .bin 固件（Hi3861）和 HAP（RK3568）
our_app/    Hi3861 端应用代码
rk3568/     RK3568 端 C++ 数据与显示引擎
rk3568_hap/ RK3568 端鸿蒙 App 源码
tools/      电脑端 UDP 接收工具
docs/       交接文档、工作日志和使用说明
scripts/    编译辅助脚本
```

## RK3568 端（鸿蒙 App）

数据采集小车的 RK3568 侧由 C++ 数据引擎和鸿蒙 App 组成，源码分别位于 `rk3568/` 和 `rk3568_hap/`。

- 设备：RK3568，OpenHarmony 4.1.7.5 / KaihongOS 4.1.2.69，API 11
- 应用：数据采集小车（`com.example.rk3568bridge`，v1.0.0）
- 已签名安装包：`firmware/rk3568/数据采集小车_RK3568_API11_signed.hap`
- 使用说明：[docs/RK3568_鸿蒙App使用说明.md](docs/RK3568_鸿蒙App使用说明.md)
- 本轮更新（2026-12-25）：底部导航为「模型 / 小车控制 / 端侧 AI」三页，地图（超声波/循迹）并入小车控制页，新增 AI 接管（第一版本地 A* 规则避障）；详见[工作日志](docs/工作日志_2026-12-25.md)
- 模型部署状态：当前没有训练/部署任何学习模型，也没有模型权重或推理运行时；「AI 接管」只是 App 中的功能名，实际由 RK3568 本地 A* 规则执行，接管验证使用本机 Mock TCP + 5 Hz 合成 UDP，不代表实车或 AI 模型部署

### 快速安装

确认 hdc 能识别设备：

```powershell
hdc list targets
```

安装并启动：

```powershell
hdc install -r firmware/rk3568/数据采集小车_RK3568_API11_signed.hap
hdc shell aa start -b com.example.rk3568bridge -a EntryAbility
```

该 HAP 使用 OpenHarmony 调试证书签名，签名 profile 与原开发板 UDID 绑定；换板时需重新签名。应用默认使用模拟数据，收到 UDP 8888 的 JSON 帧后会切换到真实数据。

## Hi3861 端快速使用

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
