# rk3568_bridge —— RK3568 侧软件包

按《采购与设计方案》第十二节「软件工作流程与模块划分」实现的 RK3568 端软件。
纯 C++17，无第三方依赖，可直接在 **Windows** 上用 DevEco SDK 的 clang 交叉编译（无需 Ubuntu 虚拟机）。

## 多物理量场

程序同时维护 5 个独立的标量场，各自做 IDW 插值、等值线、色标和趋势预测：

| key | 物理量 | 单位 | 来源 |
|---|---|---|---|
| `airT` | 空气温度 | °C | SHT40（flag bit0）|
| `airH` | 相对湿度 | %RH | SHT40（flag bit0）|
| `surfT` | 地表温度 | °C | DS18B20（flag bit2）|
| `lux` | 照度 | lx | BH1750（flag bit1）|
| `deltaT` | 地表-气温差 ΔT | °C | surfT − airT（衍生量）|

- 网页界面：左上角「物理量」下拉框切换；无数据的场自动置灰
- 终端界面：`--field airT|airH|surfT|lux|deltaT`
- HTTP 接口：`GET /api/state?field=airH`

## 一、模块与方案对照

| 方案里的模块 | 本工程实现 | 文件 |
|---|---|---|
| Comm-RX | UDP 接收 + 数据帧 JSON 解析（容错、丢帧统计） | `src/udp_rx.cpp`, `src/frame.cpp` |
| （时间对齐） | 时间戳队列、按 seq 最近邻查找、跳号统计 | `src/queue.cpp` |
| Reconstruction / 3D | 数据驱动的 N×N 三维网格（每格 = 一次采样点） | `src/grid.cpp` |
| UI & 3D | 网格导出为标准 **glTF 2.0 (.glb)**，带顶点颜色 | `src/glb.cpp` |
| AI Engine | 趋势预测接口 `IPredictor`；内置线性回归 / 移动平均两版 | `src/predict.cpp` |
| Concurrency | 队列/网格均为线程安全（跨平台互斥量） | `src/sync.hpp` |

## 二、数据帧契约（与 Hi3861 侧一致，v1.1）

```json
{"v":1,"dev":"h01","seq":12,"ts":1733021000123,
 "airT":26.41,"airH":58.20,"surfT":-999.0,"lux":412.0,"flag":1}
```

- 必需字段：`seq`、`ts`、`airT`、`airH`；其余缺失时取默认值
- `flag` 位：bit0 SHT40、bit1 BH1750、bit2 DS18B20（未装）、bit3 HC-SR04（未装）
- 接收端以 **RK3568 收到帧的时刻** 为权威时间（解决方案里「双板时钟不同步」）

## 三、编译

### 1. 设备端（AArch64 / RK3568）

Windows PowerShell：

```powershell
cd <仓库根目录>\rk3568
pwsh -File .\build_device.ps1
```

产物：`build\device\rk3568_bridge`（ELF64, AArch64）。

或手动：

```powershell
$sdk = 'C:\Program Files\Huawei\DevEco Studio\sdk\default\openharmony\native'
& "$sdk\llvm\bin\clang++.exe" --target=aarch64-linux-ohos --sysroot="$sdk\sysroot" `
  -std=c++17 -O2 -static-libstdc++ -I src `
  src\main.cpp src\frame.cpp src\queue.cpp src\grid.cpp src\predict.cpp src\glb.cpp src\udp_rx.cpp `
  -o build\device\rk3568_bridge
```

### 2. 主机端（本地自测，可选）

```powershell
& 'C:\Program Files\mingw64\bin\g++.exe' -std=c++17 -O2 -I src `
  src\main.cpp src\frame.cpp src\queue.cpp src\grid.cpp src\predict.cpp src\glb.cpp src\udp_rx.cpp `
  -o build\host\rk3568_bridge.exe -lws2_32
```

## 四、运行

### 1. 本地模拟（不需要板子和小车）

```powershell
.\build\host\rk3568_bridge.exe --sim --sim-seconds 120 --grid 5 --out build\host\grid.glb --csv build\host\frames.csv
```

输出示例：

```
已生成三维模型: build\host\grid.glb
样本数=120  当前=22.89 C  5分钟后=2.42 C  趋势=下降
预测器: linear-regression
网格范围: 19.83 ~ 22.89
队列: 总帧=120  丢包(跳号)=0
```

`build\host\grid.glb` 用任意 glTF 查看器（Blender / https://gltf-viewer.donmccurdy.com/）打开，
能看到 5×5 的彩色柱状网格：蓝=低温、红=高温。

### 1.5 浏览器界面（面向 OpenHarmony 4.0 / API 10 的兜底方案）

板子若是 OpenHarmony 4.0（API 10），**ArkGraphics 3D（API 12 起）不可用**。
本程序内置了一个 HTTP 服务 + 自包含 Canvas 页面，不依赖系统 3D 组件：

```powershell
# 主机测试
.\build\host\rk3568_bridge.exe --sim --sim-seconds 60 --http 8080
# 浏览器打开 http://127.0.0.1:8080/
```

设备上：

```powershell
& $hdc shell /data/local/tmp/rk3568_bridge --port 8888 --http 8080 --seconds 0
# PC 浏览器打开 http://<RK3568 的 IP>:8080/
```

页面内容：
- 左侧：**IDW 反距离加权插值**生成的连续温度场（40×40 密集网格）+ **Marching Squares 等值线** + 色标；鼠标拖动旋转、滚轮缩放
- 控件：属性过滤（下限/上限滑块，范围外灰显）、等值线层数（0~12）
- 右侧：历史温度曲线 + 5 分钟预测（虚线）
- 底部：当前温度、预测值、趋势方向、总帧数、丢帧数

数据接口：`GET /api/state` 返回 JSON（网格、历史序列、预测、统计），可被其他前端复用。

### 2. 设备上运行

```powershell
$hdc = 'C:\Program Files\Huawei\DevEco Studio\sdk\default\openharmony\toolchains\hdc.exe'
& $hdc list targets
& $hdc file send build\device\rk3568_bridge /data/local/tmp/rk3568_bridge
& $hdc shell chmod +x /data/local/tmp/rk3568_bridge
& $hdc shell /data/local/tmp/rk3568_bridge --port 8888 --seconds 120 --grid 5 --out /data/local/tmp/grid.glb --csv /data/local/tmp/frames.csv
```

### 3. 无小车联调（PC 模拟 3861 发帧）

```powershell
python tools\sim_sender.py --host <RK3568的IP> --port 8888 --rate 1 --seconds 120
```

也可以在 PC 上直接跑设备端同一程序监听 UDP：

```powershell
.\build\host\rk3568_bridge.exe --port 8888 --seconds 60 --grid 5
```

## 四·补、终端界面（无浏览器 / 无显示器时的独立形态）

板子没有连接显示器时（HDMI disconnected），Web 界面无法显示。
程序内置了纯 C++ 的终端界面，**不依赖浏览器**：

```sh
# 板子上直接看（字符灰度，任何终端都能显示）
/data/local/tmp/rk3568_bridge --sim --sim-seconds 60 --grid 5 --tui --mono --http 0

# 终端支持 ANSI 真彩色时（Windows Terminal / VS Code 终端）
/data/local/tmp/rk3568_bridge --sim --sim-seconds 60 --grid 5 --tui --http 0
```

显示内容：IDW 插值后的温度场（字符块热力图 + 等值线 + 色标）、温度趋势与预测折线、当前值/趋势/帧数。

## 五、待确认 / 后续

1. **板子 API 版本**：用 `hdc shell param get const.ohos.apiversion` 确认。本机 DevEco 是 6.0（API 20，HarmonyOS 6.0 SDK），
   若板子确实是 OpenHarmony 4.0（API 10），需要另装 OpenHarmony 4.0 SDK 才能做 HAP 应用。
2. **ArkGraphics 3D** 要求 API 12+；4.0 板子上不可用，3D 显示走：
   - 本程序导出的 `.glb`（可用 PC 查看器 / 后续高版本板子渲染）
   - 或 ArkTS 侧用 Canvas 2D 画热力网格 + 折线（API 10 可用，后续加）
3. **MindSpore Lite**（API 10 起可用）可作为 `IPredictor` 的第二个实现接入。
