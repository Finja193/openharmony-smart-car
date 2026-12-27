"""obs35-v1 观测构造（GRALP 方案 §5.1）。

顺序（35 维 float32）:
  0-12  ray[13]         dense[15*i] 的 clamp(d/300,0,1)，无效=1.0
  13-25 ray_valid[13]   1 表示 d>0
  26    goal_sin        sin((targetDeg-90)*pi/180)
  27    goal_cos        cos((targetDeg-90)*pi/180)
  28    goal_dist       clamp(targetDist/150,0,1)
  29-32 prev_action     one-hot：['0','2','3','4']，无上一动作全 0
  33    prev_action_age clamp((now-aiLastCmdAt)/1000,0,1)，无上一动作=1
  34    map_age         clamp((now-mapLastRealMs)/1500,0,1)
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence

FEATURE_VERSION = 'obs35-v1'
OBS_DIM = 35
ACTION_CMDS = ['0', '2', '3', '4']
RAY_MAX_CM = 300.0
GOAL_DIST_MAX_CM = 150.0
MAP_AGE_MAX_MS = 1500.0
PREV_AGE_MAX_MS = 1000.0


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def build_obs(dense: Sequence[float], tgt: Sequence[float],
              prev_cmd: Optional[str], prev_age_ms: float,
              map_age_ms: float) -> List[float]:
    """dense: 181 维 denseScan；tgt: [deg, dist, gx, gy]（必须存在）。"""
    if len(tgt) < 4:
        raise ValueError('obs35-v1 需要存在目标 (aiDriveTarget 返回非空)')
    obs = [0.0] * OBS_DIM
    for i in range(13):
        d = dense[15 * i]
        if d > 0:
            obs[i] = clamp(d / RAY_MAX_CM, 0.0, 1.0)
            obs[13 + i] = 1.0
        else:
            obs[i] = 1.0
            obs[13 + i] = 0.0
    theta = (tgt[0] - 90.0) * math.pi / 180.0
    obs[26] = math.sin(theta)
    obs[27] = math.cos(theta)
    obs[28] = clamp(tgt[1] / GOAL_DIST_MAX_CM, 0.0, 1.0)
    if prev_cmd in ACTION_CMDS:
        obs[29 + ACTION_CMDS.index(prev_cmd)] = 1.0
        obs[33] = clamp(prev_age_ms / PREV_AGE_MAX_MS, 0.0, 1.0)
    else:
        obs[33] = 1.0
    obs[34] = clamp(map_age_ms / MAP_AGE_MAX_MS, 0.0, 1.0)
    return obs
