# RK3568 数据采集小车与鸿蒙 App 使用说明

日期：2026-12-24

## 适用的设备与环境

- 目标板：RK3568
- 系统：OpenHarmony 4.1.7.5 / KaihongOS 4.1.2.69
- API：11（32 位用户态，armeabi-v7a）
- App：数据采集小车，包名 `com.example.rk3568bridge`，版本 v1.0.0
- 开发工具：DevEco Studio 6.1.1 或更高版本

## 仓库内相关文件

- `firmware/rk3568/数据采集小车_RK3568_API11_signed.hap`：已签名的 App 安装包
- `rk3568_hap/`：鸿蒙 App 源码（ArkTS 页面 + C++ NAPI 渲染库）
- `rk3568/`：RK3568 端 C++ 数据引擎源码
- `rk3568/README.md`：引擎的数据帧格式、编译和运行方式
- `rk3568_hap/README.md`：App 的构建、签名与调试说明

## 安装与启动

在仓库根目录执行。未配置 `hdc` 时，请使用 DevEco Studio 自带的 `hdc`，或先把 `hdc` 加入 PATH。

1. 用 USB 连接 RK3568 开发板，开启开发者模式和 USB 调试。
2. 确认电脑能识别设备：

```powershell
hdc list targets
```

3. 安装 HAP：

```powershell
hdc install -r firmware/rk3568/数据采集小车_RK3568_API11_signed.hap
```

4. 启动应用：

```powershell
hdc shell aa start -b com.example.rk3568bridge -a EntryAbility
```

仓库中的 HAP 使用 OpenHarmony 调试证书签名，签名 profile 与原开发板 UDID 绑定。如果更换开发板或安装时提示签名错误，需要连接当前板子后重新签名，步骤见下文。

## 应用功能

应用底部有 4 个页面：模型、小车控制、摄像头、端侧 AI。

- **模型**：切换 8 个物理量场；查看平面场、3D 切片、多场同屏和 3D 地图；拖动旋转；切换“渲染:C++ / 渲染:ArkTS”；打开或关闭“模拟”。
- **小车控制**：输入 Hi3861 小车 IP（默认 192.168.43.100），连接 TCP 5678；按钮对应 0 前进、1 后退、2 左转、3 右转、4 停止、q 立即采样。
- **摄像头**：预留 UDP 8899 接收端口，目前只统计帧数和字节数，图像显示暂未接入。
- **端侧 AI**：5 分钟线性预测、AR(2) 时序模型、多元回归、环境状态识别、异常事件记录、特征统计与综合建议。
- **数据源**：默认显示模拟数据；收到 UDP 8888 的 JSON 帧后会自动关闭模拟并改用真实数据。

传感帧使用 JSON，当前代码读取的字段包括 airT、airH、surfT、lux 等，可选 x、z 表示小车网格位置；完整字段以 `rk3568_hap/entry/src/main/ets/pages/Index.ets` 中的 `FrameMsg` 定义和 Hi3861 端协议为准。建议以约 1 Hz 持续上报。

## 从源码重新构建

### 鸿蒙 App

1. 准备 OpenHarmony 4.1（API 11）SDK。
2. 用 DevEco Studio 打开 `rk3568_hap/`，等待 hvigor Sync 完成，按提示配置自动签名。
3. 选择 entry 模块，执行 `Build > Build Hap(s) > Build Debug Hap(s)`，将生成的 HAP 安装到板子。

也可以使用 `rk3568_hap/` 中的命令行脚本（要求仓库根目录存在 `ohos-sdk-4.1`，且 DevEco Studio 安装在默认路径）：

```powershell
powershell -ExecutionPolicy Bypass -File .\rk3568_hap\build.ps1
powershell -ExecutionPolicy Bypass -File .\rk3568_hap\sign.ps1
```

### C++ 数据引擎

在 Windows 上可使用 `rk3568/build_device.ps1` 交叉编译得到 AArch64 的 `rk3568_bridge`；具体依赖和运行参数见 `rk3568/README.md`。

## 重新签名

`rk3568_hap/sign.ps1` 会读取当前连接的 RK3568 设备的 UDID，生成调试 profile，使用 OpenHarmony 调试证书签 HAP，然后安装。更换开发板或板端环境变化后，先重新运行 `build.ps1` 生成 unsigned HAP，再运行 `sign.ps1`。

## 常见问题

- **安装失败并提示签名校验错误**：HAP 的 profile 与当前板子 UDID 不一致，按“重新签名”一节处理。
- **构建时提示找不到 hvigor.js**：删除工作区的 `.hvigor/project_caches` 后重新 Sync/构建。
- **命令行构建提示 symlink/EPERM**：Windows 未开启开发者模式或当前用户没有创建符号链接权限；可开启 Windows 开发者模式，或直接用 DevEco Studio 构建。
- **界面一直是模拟数据**：板子未联网，或未收到 UDP 8888 数据帧；先检查板端网络和 Hi3861 推流。
- **小车控制连接失败**：确认小车和 RK3568 在同一网络，IP 填写的是 Hi3861 端地址，端口为 TCP 5678。

## 已知限制

- RK3568 板端 wlan0/eth0 尚未接通，真实 Hi3861 UDP 帧还没有完成联调，当前以模拟数据演示为主。
- 摄像头只完成 UDP 8899 监听和计数，JPEG 解码显示未实现。
- 端侧 AI 使用 ArkTS 端内算法，MindSpore Lite 模型尚未导入。

## 安装包校验

`firmware/rk3568/数据采集小车_RK3568_API11_signed.hap` 的 SHA-256 为：

```text
ed64c65c155d6ae763db2bb01cd28bb183157ebdf40055fa4adda39ee538bb56
```
