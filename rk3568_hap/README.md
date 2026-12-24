# rk3568_hap —— RK3568 的 HAP 工程（API 11）

板子：RK3568，OpenHarmony 4.1.7.5 / KaihongOS 4.1.2.69，**API 11**，32 位用户态（armeabi-v7a）。

应用名：**数据采集小车**；图标/启动封面：`design/icon_1024.png`、`design/icon_512.png`
（3D 热力地形 + 小车位置标记，生成脚本 `tools/make_icon.py`）。
`AppScope/resources/base/media/app_icon.png` 与 `entry/.../media/icon.png` 均为 512×512 新图标，
启动封面底色改为 `#0B1424`（`entry/.../element/color.json`）。

## 1. SDK 准备（API 11）

1. 下载并解压 OpenHarmony 4.1.7.5 SDK（`ohos-sdk-windows_linux-public.tar.gz`，2.2 GiB）
   → `%USERPROFILE%\ohos-sdk-4.1\ohos-sdk\windows\` 下有 5 个 zip（ets/js/native/previewer/toolchains）
2. 解压 5 个 zip 到工作区：

```powershell
$dst = '<仓库根目录>\ohos-sdk-4.1'
Get-ChildItem '<用户目录>\ohos-sdk-4.1\ohos-sdk\windows\*.zip' | ForEach-Object {
    tar.exe -xf $_.FullName -C $dst
}
```

3. 改成 DevEco 6 / hvigor 6 识别的目录布局：

```
ohos-sdk-4.1/
  default/
    sdk-pkg.json            # apiVersion 11
    openharmony/
      ets/ js/ native/ previewer/ toolchains/
  11 -> default/openharmony   # junction（hvigor 6.20.0 按 <sdk>\<api>\ 查找组件）
```

创建 junction：

```powershell
cmd /c mklink /J "C:\...\ohos-sdk-4.1\11" "C:\...\ohos-sdk-4.1\default\openharmony"
```

`default\sdk-pkg.json` 内容见本目录上一级的 `ohos-sdk-4.1\default\sdk-pkg.json`。

## 2. 构建

hvigor 6.20.0 从华为 npm 源安装（npmmirror 没有 @ohos 包）：

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
```

脚本会设置：

| 变量 | 值 |
|---|---|
| `OHOS_BASE_SDK_HOME` / `DEVECO_SDK_HOME` | `<工作区>\ohos-sdk-4.1` |
| `HVIGOR_USER_HOME` | `<工作区>\.hvigor` |
| `npm_config_registry` | `https://repo.harmonyos.com/npm/` |

关键工程配置：
- `build-profile.json5`：`compileSdkVersion: 11`、`compatibleSdkVersion: 11`、`runtimeOS: OpenHarmony`（都在 `app.products[]` 里，新版 schema）
- `hvigor/hvigor-config.json5`：`modelVersion 5.0.0`、`hvigorVersion 6.20.0`
- `oh-package.json5`：`modelVersion 5.0.0`

产物：`entry\build\default\outputs\default\entry-default-unsigned.hap`

## 3. 签名与安装

```powershell
powershell -ExecutionPolicy Bypass -File .\sign.ps1
```

用 SDK 自带的 OpenHarmony 调试证书（`toolchains\lib\OpenHarmony.p12` + `UnsgnedDebugProfileTemplate.json`）：

1. 把 bundleName `com.example.rk3568bridge` 和**设备 UDID** 填进 profile 模板
2. `hap-sign-tool sign-profile` → `signing\profile-debug.p7b`
3. `hap-sign-tool sign-app` → `signing\entry-default-signed.hap`
4. `hdc install -r` 安装

## 4. 当前状态（已在板载屏幕上验证）

- ✅ API 11 SDK 就绪，HAP 构建、签名、安装成功（`apiCompatibleVersion=11`、`apiTargetVersion=11`）
- ✅ 板载显示可用：`snapshot_display -i 0` 返回 **1920×1200**，已用截图 + `uitest uiInput click`
  逐页验证「模型 / 小车控制 / 摄像头 / 端侧 AI」和「平面场 / 3D 切片 / 多场同屏」
- ✅ `UDP bind 8888 ok`、`camera UDP bind 8899 ok`、`canvas ready w=1920 h=617`
- ✅ 模拟数据持续产生（日志 `frames=30/60...`），界面数值/曲线同步刷新

### 页面（`entry/src/main/ets/pages/Index.ets`）

**模型页**
- 8 个物理量场切换：空气温度 / 相对湿度 / 地表温度 / 照度 / 地表-气温差 / 露点 / 体感 / 绝对湿度
- 平面场：IDW 插值（p=2，同时做 2 次 3×3 平滑）→ 26×26 密集场，4 条 Marching Squares 等值线；
  透视投影，按深度排序填色，面片外扩 1.5% 消除接缝；色标/范围/帧数标注
- **C++ 渲染引擎**（`entry/src/main/cpp/napi_init.cpp` → `entry/libs/armeabi-v7a/libentry.so`）：
  **平面场、3D 切片、多场同屏** 的 IDW / 平滑 / 透视 / 光照 / 等值线 / 光栅化在 native 完成，返回 RGBA；
  ArkTS 用 `image.createPixelMap` + `ctx.drawImage` 贴图，只叠加色标和文字。
  视图上方有「渲染:C++ / 渲染:ArkTS」切换按钮用于对比。
- **3D 透视/光照**：`OrbitCam` 轨道相机（yaw/pitch，透视 fov 40°），
  面片法线 × 光方向做明暗，远景轻微雾化，地面网格做深度参照；
  在画布上**拖动可旋转视角**（横向改 yaw、纵向改 pitch，限制 0.30~1.40 rad）
- 3D 切片：native 10×10×5 体数据（半分辨率渲染后放大），5 层水平切片叠合
  （纵向间距 2.0、α=0.45 半透明、按深度排序）+ 体积线框 + 每层白色边界 + 色标
- 多场同屏：8 个场 **4×2 并排小三维模型**（透视 + 光照，每个独立投影、按场着色、标注范围），
  选中场蓝色边框；此视图隐藏下方趋势图，让模型占满空间
- **3D 地图**：地面网格 + 地形曲面 + 采样轨迹（青色线与采样点）+ 小车当前位置标记（红色竖线、圆点、"小车"标签）
  - 位置优先取帧里的可选字段 `x`,`z`（网格坐标 0..4）；帧里没有时按 `seq % 25` 推算格子
  - 轨迹高度跟随当前选中场的插值曲面
- 预测：最近 60 帧线性回归外推 300 步（5 分钟），并做波动范围限幅（±0.5×近期极差），趋势图蓝色历史 + 橙色虚线预测
- 数据源：`UDP 8888`（JSON 帧）；"模拟"开关用于演示，收到真实 UDP 帧会自动关闭模拟

**小车控制页**
- `TCP 5678` 客户端：IP 输入框 + 连接/断开
- 方向按钮：前进 '0' / 后退 '1' / 左转 '2' / 右转 '3' / 停止 '4' / 立即采样 'q'
  （与 `hi3861_app/car_app.c` 的 `tcp_server_task` 完全一致）
- 状态行显示连接/发送结果，断开自动停车的逻辑在 Hi3861 端

**摄像头页（预留）**
- 已绑定并监听 `UDP 8899`，收到帧后显示帧数/最后一帧字节数
- 页面为占位框 + 说明；JPEG→PixelMap 显示待接入（协议位置已预留）

**端侧 AI 页**（模型 v2，顶部状态条：样本数 / 窗口 / 推理耗时）
- 5 分钟预测（每个场一行，最近 60 帧线性回归 + 波动范围限幅）
- **AR(2) 时序模型**：最近 120 个转移在线最小二乘拟合 a1/a2/c，一步预测下一帧，
  显示 R² / RMSE / 系数（作用于当前选中的场）
- **多元线性回归**：ΔT ← (airT/30, airH/100, lux/1000, 1)，在线最小二乘，
  显示系数公式、R²、本次预测值 vs 实际值
- **softmax 环境状态识别**：舒适/偏热/偏冷/潮湿/干燥/强光，6 类概率 + 字符条形图
  （权重为固定判别权重，非训练得到）
- **异常事件记录**：4 个量滑窗 z-score（|z|>3） + 气温跳变（单帧变化 >1.5°C），
  带 5 帧冷却，保留最近 6 条事件
- **特征统计表**：8 个场最近 60 帧的 当前/均值/标准差/最小/最大
- **综合建议**：由状态判别 + 5 分钟趋势 + 异常事件合成
- **模型信息**：输入 8 个物理量、窗口 60 帧、1 Hz、在线最小二乘、
  ArkTS 端内推理；MindSpore Lite 推理接口预留（模型文件待导入）
- AI 页独立刷新：每帧都会更新模型状态（即使不在模型页）

### 性能

- 早期：48×48 网格 + 8 级等值线 + 逐面片描边把 UI 线程占满（CPU 93%，卡顿）
- ArkTS 渲染（透视/光照）实测（`redraw ms` 每 10 帧记录一次）：
  - 平面场 26×26 ≈ 340 ms
  - 多场同屏 8×12×12 ≈ 440 ms
  - 3D 切片 12×12×5 ≈ 302 ms
  - CPU 累计约 53%（1 帧/秒数据）
- C++ native 渲染（同一 HAP，1 帧/秒数据）：
  - 平面场：native 36~40 ms，含 PixelMap 异步总耗时 ~100 ms，同步 redraw 53~93 ms
  - 多场同屏：native 93 ms，总耗时 112 ms
  - 3D 切片：native 22~24 ms（半分辨率 10×10×5，5 层透明混合），总耗时 81~85 ms
  - 优化前体渲染曾 557~1187 ms，改整数 alpha 混合 + 半分辨率后降下来
  - CPU 累计 21~30%
- 拖动旋转修复：native 渲染异步期间**不再清空画布**，旋转请求只标记 pending；
  当前帧完成后自动用最新相机再渲染一帧，所以拖动时模型不会消失。

### C++ 渲染 A/B 实测（同一 HAP，1 帧/秒数据）

在模型页用「渲染:C++ / 渲染:ArkTS」按钮来回切换，日志（`redraw ms` / `native ms`）对比：

| 渲染路径 | 同步 redraw | native 渲染调用 | 含异步贴图总耗时 | 进程 CPU 累计 |
|---|---|---|---|---|
| ArkTS Canvas | 366~370 ms | — | 366~370 ms | ~53% |
| C++ native + PixelMap | 53~93 ms | 36~74 ms | 100~138 ms | 21~30% |

- 结论：**UI 线程阻塞从约 370 ms 降到 55~95 ms**，CPU 占用明显下降，拖动旋转更跟手；
  总耗时 100~138 ms 里包含 `createPixelMap` 和 `drawImage` 的异步/OOP 开销。
- 注意：native 现在接管了平面场、3D 切片、多场同屏；3D 地图、趋势图、AI 计算和数据接收仍在 ArkTS。
- 踩坑记录：`ctx.createImageData + data.set` 在 1920×617 下会把 UI 线程卡死（CPU 91%），
  最终采用 PixelMap 方案；PixelMap 的 RGBA 显示通道与写入顺序相反，native 端按 BGR 写入后颜色才正确。
- 模拟数据改为"按格子空间分布 + 慢时变"，场看起来不再是一条条时间条纹

### 已知限制

- 真机网络未接：板子当前 `wlan0` 未连、`eth0` 无 carrier，所以 **Hi3861 真实 UDP 帧还没联调**；
  目前用模拟数据验收。网络配好后 HAP 会直接收 `UDP 8888`
- MindSpore Lite 模型未落地（仅预留说明与数据结构）；需要 `.ms` 模型文件 + NAPI 封装
- 摄像头 JPEG 解码显示未实现（仅监听与计数）
- 屏幕上的"未激活 kaihongOS"是系统水印，不属于应用

## 5. 下一步

1. 板子联网后联调 Hi3861 的真实 UDP 帧
2. 决定端侧 AI：导入 `.ms` 模型文件（MindSpore Lite）或在 ArkTS 里继续增强模型
3. 接入摄像头 JPEG 流并显示
4. 配置 `wlan`/`eth` 后测试小车控制页（TCP 5678）
