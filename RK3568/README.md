# RK3568 开发板端改动（2026-12-27）

本目录汇总 **RK3568 侧（鸿蒙 App + 端侧 AI 模型）** 的改动，按需求放到 `f` 分支的 `RK3568/` 目录下留档。
`RK3568` 分支仍由同学维护（同学于 12-27 推送了 KNN 交付包 `68b43ab`），本目录不直接改动该分支。

## 一、基线

- 代码基线：同学的 **KNN 环境检测** 版 `rk3568_hap`（`Index.ets`，含 KNN 正常/异常/学习中状态与「重新学习」按钮）；
- 本次在其上完成：
  1. **「端侧 AI」页面呈现改版**（只改 `aiPage()`，其它页面/顶栏/底栏/绘制字号保持原样）；
  2. **GRALP 离散策略模型接入「AI 接管」**（新增 `ets/ai/*`、模型 rawfile、A* 影子模式、模型接管安全门控、控制器切换按钮）；
  3. **A* 安全距离参数缩小**（`AI_TARGET_MIN_CM` 60→20、`AI_FRONT_STOP_CM` 35→20、起始格搜索半径 30→20）。

## 二、目录

```
RK3568/
├─ README.md                         本说明
├─ entry-default-signed.hap          现已装在 RK3568 上的已签名 HAP（可直接 hdc install -r）
├─ rk3568_hap/                       只列出本次改动/新增的源文件（相对 rk3568_hap 工程的路径）
│  └─ entry/src/main/
│     ├─ ets/pages/Index.ets         含 KNN + 端侧 AI 页改版 + GRALP 接入 + 安全距离 20cm
│     ├─ ets/ai/PolicyTypes.ets      GRALP 策略类型定义（Meta / InferResult）
│     ├─ ets/ai/GralpDiscretePolicy.ets  JSON 权重加载（指纹/feature 校验）+ 双精度前向 softmax 推理
│     └─ resources/rawfile/models/gralp_discrete_v1/
│        ├─ policy_v1.json           MLP 35→128→128→4 权重（量化 int，187KB）
│        └─ meta.json                feature_version=obs35-v1、confidence_threshold=0.5、FNV 指纹 362627047
└─ gralp_train/                      GRALP 离散策略训练工程（源码 + 导出模型 + 评测/Mock 证据，不含 data/venv）
   ├─ README.md
   ├─ env/{astar.py,obs.py,sim.py}
   ├─ tools/{collect_dataset,train_bc,train_ppo,export_policy,eval_report,mock_server,inject_udp}.py
   ├─ exported/gralp_discrete_v1/{policy_v1.json,meta.json}
   └─ reports/{eval_report.json,evidence/}
```

> 说明：`Index.ets` 是完整文件（约 4100 行），基于同学 KNN 版；若同学后续在 `RK3568` 分支继续改，
> 建议按「`aiPage()` 函数 + GRALP 相关字段/方法」分段合并，避免整文件覆盖。

## 三、主要改动点

### 1. 「端侧 AI」页面（`aiPage()`）
- 顶部 **KNN 环境检测状态条**：状态色点 + 状态大字（正常/异常/学习中/无数据/数据中断）+ 样本与距离信息 + 高对比「重新学习」按钮；
- **端侧 AI 推理状态行**：样本/窗口/耗时 + 「模型 v2 · 在线学习」徽标；
- **综合建议**做成高亮结论卡（蓝框 + 绿色「AI 结论」标记 + 22 号字）；
- 左列：环境舒适度（36 号大数字）、环境状态识别、5 分钟预测（17 号字）；
- 右列：AR(2) 一步预测（32 号字）、多元回归、异常事件记录、特征统计（15 号字/25 行高）；
- 底部模型信息卡；整体字号 11→15~36、加深底色与描边、强化分区。
- 数据、交互、业务流程均未改动。

### 2. GRALP 离散策略接入「AI 接管」
- 模型：`obs35-v1`（35 维）→ 128 → 128 → 4（动作 `0 前进 / 2 左转 / 3 右转 / 4 停止`，禁输出后退 `1`）；
- `Index.ets` 新增：
  - 状态：`aiController`（`astar` | `model`）、`modelReady`、`modelStateText`、`modelInfoText`、`shadowText` 等；
  - `initGralpModel()`：启动时从 rawfile 读 `policy_v1.json` / `meta.json`，校验 `feature_version` 与权重量化 FNV 指纹；
  - `buildModelObs()`：按 obs35-v1 组 35 维向量（13 rays 归一化 + 13 valid + goal sin/cos/dist + prev action one-hot + prev_age + map_age）；
  - `aiDrivePlan()` 尾部：
    - 控制器为 `astar`：模型**影子运行**，只统计与 A* 命令一致率（界面 `影子一致 x/y (xx%)`），不参与控制；
    - 控制器为 `model`：模型命令经**安全门控**后下发：推理 >50ms / 置信度 <0.5 / 非法动作 / A* 判定无可执行方向 → 强制 `4` 停止并显示原因；
  - 车控页新增模型状态行与 **「试用 GRALP 模型 / 切回 A* 控制器」** 按钮（AI 接管总开关仍是「AI 接管」按钮；「A*局部避障 · 手动优先」是写死说明文字，不代表当前控制器）。
- 训练与验证结果见 `gralp_train/README.md`：
  - BC 基线 val 98.92% / test 99.39%；闭环对比 A* 碰撞率 10% vs 10%、动作一致率 98.75%；
  - Mock 实测（PC Mock TCP 5678 + 注入 UDP 8888 帧）：影子一致 43/44 (98%)；模型激活「AI接管中(GRALP)：前进 · 置信 100% · 21ms」。
  - **真实小车 GRALP 行驶测试尚未进行**（需空旷场地 + 人工监护）。

### 3. A* 安全距离（`Index.ets` 常量）
| 常量 | 原值 | 现值 |
|---|---:|---:|
| `AI_TARGET_MIN_CM` | 60 | 20 |
| `AI_FRONT_STOP_CM` | 35 | 20 |
| 起始格搜索半径（`aiDriveNearestFreeCell(grid,0,0,…)`） | 30 | 20 |
| `AI_CLEARANCE_CM` | 20 | 20（未变） |

## 四、编译与安装（本机环境）

- SDK：OpenHarmony 4.1-Release（API 11），解压在 `D:\ohos-sdk-4.1`（本机下载 `ohos-sdk-windows_linux-public.tar.gz`，sha256 校验一致）；
- 构建：`hvigorw.bat assembleHap --mode module -p product=default -p module=entry@default -p buildMode=debug --no-daemon`
  - 环境变量：`OHOS_BASE_SDK_HOME` / `DEVECO_SDK_HOME` 指向 `D:\ohos-sdk-4.1`，`HVIGOR_USER_HOME`、`npm_config_cache`、`npm_config_userconfig=.npmrc.tmp`（pnpm 走 npmmirror，`@ohos` 走 repo.harmonyos.com）；
  - 原生 `libentry.so` 用 SDK `native\llvm\bin\clang++.exe` 以 `--target=arm-linux-ohos --sysroot=...` 编译；
- 签名：SDK `toolchains\lib\hap-sign-tool.jar`，默认调试证书（`OpenHarmony.p12`，密码 123456）签 profile(p7b) + HAP；
- 安装：`hdc install -r entry-default-signed.hap`；启动：`hdc shell aa start -b com.example.rk3568bridge -a EntryAbility`。

## 五、使用提醒

- App 启动后自动加载模型（hilog 会打印 `GRALP 模型：已加载 (obs35-v1 · 指纹 362627047) ready=1`）；
- 车控页：IP 输入框填小车地址（当前 `192.168.1.247`）→「连接」→「试用 GRALP 模型」→「AI 接管」；
- 车控用的是 TCP 5678 单字符协议（`0`前进 `1`后退 `2`左转 `3`右转 `4`停止 `q`立即采样），前进/后退等手动控制正常；
- 模型参考仓库 https://github.com/hnsqdtt/GRALP 无 LICENSE 文件，按交接文档 §0 应由项目负责人/作者确认许可；`gralp_train` 为独立实现，未拷贝其代码与权重。
