# RK3568 GRALP 离散策略接入 / 训练工程（rk3568_ai）

按交接文档《AI接管_GRALP接入方案与交接_2026-12-27.md》实现：在现有 App「AI 接管」里接入
GRALP（PPO 局部导航策略）改造后的**离散策略小模型**（35 → 128 → 128 → 4，obs35-v1）。

- 参考仓库：https://github.com/hnsqdtt/GRALP（本地克隆 `D:\GRALP`；注意：该仓库没有 LICENSE 文件，按交接文档 §0 需项目负责人/作者确认许可；本工程为独立实现，没有拷贝其代码或权重）
- App 基线：`Finja193/openharmony-smart-car` 分支 `RK3568` + 同学 KNN 版 `Index.ets`（`D:\xxt`）+ 本次 aiPage 界面改版

## 目录

```
rk3568_ai/
├─ .venv/                     Python 3.13 训练环境 (torch 2.8.0+cpu, numpy, onnx, onnxruntime)
├─ env/
│  ├─ astar.py                A* 教师：Index.ets aiDrivePlan 规则的 Python 逐行复刻
│  ├─ obs.py                  obs35-v1 观测构造（35 维 float）
│  └─ sim.py                  与车一致的 2D 仿真（13 方向/0~180°/300cm 增量扫描、命令动力学、随机场景）
├─ tools/
│  ├─ collect_dataset.py      采集 A* 教师数据集（按场景种子切分 train/val/test）
│  ├─ train_bc.py             B0 行为克隆：MLP 35→128→128→4，类别加权交叉熵
│  ├─ train_ppo.py            P1 PPO 微调（GRALP PPO 离散版：Categorical 头 + 共享 trunk value head）
│  ├─ export_policy.py        导出 policy_v1.json + meta.json（含 FNV-1a 权重指纹）
│  ├─ eval_report.py          离线指标 + 闭环仿真对比(A* vs 模型) + 固定样例
│  ├─ mock_server.py          测试用 Mock TCP 5678 服务器
│  └─ inject_udp.py           测试用 UDP 8888 真实格式帧注入器
├─ data/sim_astar_v1/         train.npz / val.npz / test.npz / dataset_meta.json
├─ runs/{bc_v1,ppo_v1}/       model.pt / metrics.json
├─ exported/gralp_discrete_v1/  policy_v1.json + meta.json（部署到 App rawfile）
└─ reports/                   eval_report.json / fixed_cases.json / evidence/
```

## 数据契约（与 App 端完全一致）

- 观测 `obs35-v1`：`[13 ray][13 ray_valid][goal_sin,goal_cos,goal_dist][prev_action one-hot(0/2/3/4)][prev_action_age][map_age]`
- 动作：`0→'0' 前进, 1→'2' 左转, 2→'3' 右转, 3→'4' 停止`；**禁止输出 '1' 后退**
- denseScan / 网格 / 目标 / A* 命令：与 `Index.ets` 常量一致（15cm 网格 40×20、净空 20cm、目标 60~150cm/30~150°、前视 40cm、前方 35cm 停止阈值等）

## 复现命令

```powershell
cd D:\rk3568_ai
.venv\Scripts\python.exe tools/collect_dataset.py --out data/sim_astar_v1 `
    --train-scenes 0:1200 --val-scenes 1000:1120 --test-scenes 2000:2120 --max-ticks 220
.venv\Scripts\python.exe tools/train_bc.py --data data/sim_astar_v1 --out runs/bc_v1 --epochs 60
.venv\Scripts\python.exe tools/export_policy.py --ckpt runs/bc_v1/model.pt --out exported/gralp_discrete_v1 --method bc --seed 0
.venv\Scripts\python.exe tools/eval_report.py --data data/sim_astar_v1 --policy exported/gralp_discrete_v1 --out reports --test-scenes 2000:2120
# PPO 微调（可选，较长；从 BC 权重初始化）
.venv\Scripts\python.exe tools/train_ppo.py --bc-ckpt runs/bc_v1/model.pt --out runs/ppo_v1 --iters 120
```

## 训练结果（本次实测）

数据集 sim_astar_v1（A* 教师闭环）：train 1200 场景 / 36,233 样本；val 120 场景 / 3,625；test 120 场景 / 3,455。
动作分布（train）：前进 51.4%、停止 41.8%、左转 4.7%、右转 2.1%。

B0 行为克隆（runs/bc_v1，60 epochs）：
- val acc **98.92%**；test acc **99.39%**
- test 各类：前进 P0.996/R0.993、左转 P0.953/R1.000、右转 P0.887/R0.982、停止 P1.000/R0.995
- 闭环仿真对比（test 120 场景，同安全时序）：

| 指标 | A* 教师 | GRALP 离散模型(BC) |
|---|---|---|
| 碰撞率 | 10.0% | 10.0% |
| 平均存活 ticks | 63.2 | 62.9 |
| 平均行进 cm | 111.9 | 111.4 |
| 与教师动作一致率 | — | 98.75% (3397/3440) |
| 低置信度次数 | — | 1 |

导出模型：`policy_v1.json` 187,407 B；`weights_sha256=15c5faf168b51f43...`；
`weights_fingerprint(FNV-1a)=362627047`（meta 与 App 校验值一致）。

一致性与对齐验证：
- Python(numpy) vs JS 前向（与 ArkTS 相同 IEEE-754 双精度）：12 个固定样例概率最大误差 **1.08e-17**，argmax 全一致
- 取整口径：权重指纹需 `Math.floor(v*1e5 + 0.5)`（JS `Math.round` 语义）；Python `round()` 是银行家舍入会导致 753 个权重差 1 → 已统一修正
- RK3568 真机 hilog：`gralp model: GRALP 模型：已加载 (obs35-v1 · 指纹 362627047) ready=1`

## RK3568 App 接入（rk3568_hap）

- 新增 `entry/src/main/ets/ai/PolicyTypes.ets`、`GralpDiscretePolicy.ets`（纯 ArkTS 前向 + obs35-v1 指纹校验）
- 模型文件：`entry/src/main/resources/rawfile/models/gralp_discrete_v1/{policy_v1.json, meta.json}`
- `Index.ets`：
  - `aiController: 'astar' | 'model'`（默认 A*，页面上有「试用 GRALP 模型 / 切回 A* 控制器」调试开关）
  - `buildModelObs(dense, target)` 严格按 obs35-v1；`aiDrivePlan()` 中：
    - A* 控制时模型**影子运行**并统计动作一致率（UI 显示「影子一致 x/y (%)」）
    - 模型接管时经过安全门控：推理超时(>50ms)/低置信度(<0.5)/非法动作/A* 无可执行方向 → 强制 `4` 并显示原因；所有 A* 原有安全门控（TCP/模拟数据/超时/目标/前向净空）保留
  - 所有原有手动/心跳/断开/超时停车逻辑未改
- 构建/签名：`D:\ohos-sdk-4.1`（OpenHarmony 4.1.7.5 API11 SDK，见下）

## 构建环境（SDK）

- SDK 解压位置：`D:\ohos-sdk-4.1\default\openharmony` + junction `D:\ohos-sdk-4.1\11`
- hvigor：DevEco Studio 5.1.1 自带 `C:\Program Files\Huawei\DevEco Studio\tools\hvigor`；
  npm 源需用 `D:\openharmony_car_github\.npmrc.tmp`（registry=npmmirror + @ohos=repo.harmonyos.com）
- 签名：SDK `toolchains\lib\OpenHarmony.p12` + `UnsgnedDebugProfileTemplate.json`，设备 UDID 绑定本机 RK3568

## Mock 集成测试证据（reports/evidence/）

- `mock_tcp.log`：PC 192.168.1.30:5678 Mock 服务器收到的命令记录（含模型接管阶段的 0/2/3 命令）
- `ui_active_model_text.txt`：`AI接管中(GRALP)：前进 · 目标 90°/150cm · GRALP 135cm · 置信 100% · 21ms`
- `ui_shadow_astar_text.txt`：`当前控制器：A* 规则 · 影子一致 43/44 (98%)`、`模型建议：前进 98% · 22ms`
- `mock_active_model.jpeg`：模型接管中截图

## 已知限制 / 未完成

- 车端命令语义与 2 秒无命令自动停车已由 `car_ctrl_demo` 固件提供（12-25 已验证），但 **GRALP 主动接管未做真实小车运动测试**（需空旷场地 + 人工监护 + 负责人许可）
- 仿真速度参数（前进 22 cm/s、转向 55°/s）为保守估计，未做实测标定；实车前需标定
- 本轮 App 的模型测试为 Mock TCP（PC 5678）+ 注入 UDP 帧（PC→RK3568:8888）+ 真实小车遥测并存环境；未在真车上直接启用模型控制
- PPO（M3）：见 `runs/ppo_v1`（如已完成）/ 本轮结果以 BC 基线为最终交付口径；若只完成 BC，文档/汇报中不得称为「GRALP PPO 已部署」
- GRALP 许可未确认（仓库无 LICENSE）
