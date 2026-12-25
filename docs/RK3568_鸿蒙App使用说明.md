# RK3568 数据采集小车与鸿蒙 App 使用说明

日期：2026-12-25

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
- `docs/工作日志_2026-12-25.md`：本轮地图、AI 接管、页面合并和本地基线记录
- `docs/evidence/`：地图、AI 接管和合并 UI 的验证截图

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

> **模型部署状态**：当前没有训练/部署学习模型，没有模型权重或推理运行时；下文的「AI 接管」是功能名，第一版实际为 RK3568 本地 A* 规则，所有接管验证均使用本机 Mock TCP + 合成 UDP，不是模型推理验收或实车测试。「端侧 AI」页面使用 ArkTS 端内统计算法，同样没有训练模型。

应用底部有 3 个页面：模型、小车控制、端侧 AI。

- **模型**：切换 8 个物理量场；查看平面场、3D 切片、多场同屏和 3D 地图；拖动旋转；切换“渲染:C++ / 渲染:ArkTS”；打开或关闭“模拟”。
- **小车控制**：输入 Hi3861 小车 IP（默认 192.168.43.100），连接 TCP 5678；按钮对应 0 前进、1 后退、2 左转、3 右转、4 停止、q 立即采样。
  页面左栏为超声波/循迹地图（量程 3 m，以小车为原点），右栏为 TCP 车控与 AI 接管（A* 规则版，非学习模型）；地图与 AI 路径同屏显示。
- **AI 接管（第一版，规则版，非学习模型）**：使用本地 A* 局部避障，自动输出 0/2/3/4，保留手动按钮优先、前方安全停车、遥测超时/模拟切换/TCP 断开退出。启用需要 TCP 已连接、当前不是模拟数据，且最近 1.5 s 内有真实地图字段；A* 路径用绿色折线和目标十字显示。
- **端侧 AI**：5 分钟线性预测、AR(2) 时序模型、多元回归、环境状态识别、异常事件记录、特征统计与综合建议。
- **数据源**：默认显示模拟数据；收到 UDP 8888 的 JSON 帧后会自动关闭模拟并改用真实数据。

传感帧使用 JSON，当前代码读取的字段包括 airT、airH、surfT、lux 等，可选 x、z 表示小车网格位置；地图字段为可选的 `dist`/`ir_l`/`ir_r`/`servo_deg`。完整字段以 `rk3568_hap/entry/src/main/ets/pages/Index.ets` 中的 `FrameMsg` 定义和 Hi3861 端协议为准。真实环境帧建议约 1 Hz；AI 接管需要更高频的真实地图帧（建议 ≥5 Hz），App 会把环境模型喂入频率限制在约 1 Hz。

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

- RK3568 板端 wlan0 已联网；真实 Hi3861 高频地图遥测和 TCP 5678 AI 接管尚未实车联调，目前 AI 接管使用本机 Mock TCP 与合成 UDP 帧验证，真实传感器仍需小车端配合。
- 原摄像头页已移除，`UDP 8899` 预留监听也已移除；摄像头恢复时需要另定视频通道和页面。
- 地图与 AI 接管只使用局部地图，没有全局定位、航向和里程计，不能可靠做全局路线规划；当前 A* 接管不会自动后退，没有速度闭环。真实自动行驶前需要小车端安全停车（建议限速），并在空旷场地人工监护测试。
- 端侧 AI 使用 ArkTS 端内算法，MindSpore Lite 模型尚未导入；基于电脑的远程模型推理方案已评估但暂缓。

## 安装包校验

`firmware/rk3568/数据采集小车_RK3568_API11_signed.hap` 的 SHA-256 为：

```text
40a7d819a28300b5a2fcec8cddc5083397121e391888ceda58b9d53bfe1ec012
```
