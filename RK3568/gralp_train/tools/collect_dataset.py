"""采集 A* 教师数据集（GRALP 方案 §6.2）。

逐场景仿真：13 方向增量扫描 → denseScan → aiDrivePlan(A*) → obs35-v1 / label。
输出 data/sim_astar_v1/{train,val,test}.npz + dataset_meta.json

用法:
  python tools/collect_dataset.py --out data/sim_astar_v1 \
      --train-scenes 0:300 --val-scenes 1000:1050 --test-scenes 2000:2050 --max-ticks 500
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from env.astar import (ACTION_CMDS, AI_CMD_HOLD_MS, AI_STALE_MS, AI_TICK_MS,  # noqa: E402
                       CMD_TO_ACTION, dense_scan, plan_astar)
from env.obs import FEATURE_VERSION, build_obs  # noqa: E402
from env.sim import Sim, SimConfig  # noqa: E402


def rollout_episode(seed: int, max_ticks: int, cfg: SimConfig,
                    collect: bool = True) -> Tuple[List[List[float]], List[int], Dict]:
    """一个场景的教师闭环仿真，返回 (obs_list, action_list, stats)。"""
    sim = Sim(seed, cfg)
    sim.reset(seed)
    last_cmd = '4'          # aiDriveStart(): aiLastCmd='4'
    last_cmd_at = 0
    sim.last_cmd = None
    last_plan_serial = -1
    plan_ok = True
    obs_list: List[List[float]] = []
    act_list: List[int] = []
    cmds = {'0': 0, '2': 0, '3': 0, '4': 0}
    n_plan = 0
    n_sample = 0
    n_no_target = 0
    px, py = sim.x, sim.y
    stationary = 0

    for tick in range(max_ticks):
        now = sim.time_ms
        ang = sim.tick_scan()
        if ang is not None:
            sim.map_last_real_ms = now
            sim.map_real_serial += 1

        desired = '4'
        fresh = (sim.map_last_real_ms >= 0 and now - sim.map_last_real_ms <= AI_STALE_MS)
        if fresh and sim.map_real_serial != last_plan_serial:
            last_plan_serial = sim.map_real_serial
            n_plan += 1
            dense = dense_scan(sim.map_dist)
            res = plan_astar(dense)
            plan_ok = res.ok
            desired = res.cmd if res.ok else '4'
            if collect and len(res.target) >= 4:
                obs = build_obs(dense, res.target, sim.last_cmd,
                                now - last_cmd_at if sim.last_cmd else 0,
                                now - sim.map_last_real_ms)
                obs_list.append(obs)
                act_list.append(CMD_TO_ACTION[desired])
                n_sample += 1
            elif collect and len(res.target) < 4:
                n_no_target += 1
        else:
            desired = sim.last_desired if hasattr(sim, 'last_desired') else '4'
        sim.last_desired = desired  # type: ignore[attr-defined]

        # aiDriveTick 发送逻辑（保持 300ms 最小切换间隔 / 500ms 心跳）
        can_change = (desired != last_cmd
                      and (desired == '4' or last_cmd == '4' or last_cmd == ''
                           or now - last_cmd_at >= AI_CMD_HOLD_MS))
        heartbeat = last_cmd != '' and now - last_cmd_at >= 500
        if can_change or heartbeat:
            last_cmd = desired
            last_cmd_at = now
            sim.last_cmd = desired
            sim.last_cmd_at_ms = now
            cmds[desired] = cmds.get(desired, 0) + 1
        else:
            sim.last_cmd = sim.last_cmd or '4'
            sim.last_cmd_at_ms = sim.last_cmd_at_ms

        sim.apply_motion(last_cmd)
        sim.advance(AI_TICK_MS)
        if sim.collided:
            break
        # 连续长时间原地不动（死路/无目标，教师发 4）则提前结束，避免重复样本
        if abs(sim.x - px) < 0.05 and abs(sim.y - py) < 0.05 and tick > 40:
            stationary += 1
            if stationary >= 12:
                break
        else:
            stationary = 0
        px, py = sim.x, sim.y

    stats = {
        'seed': seed,
        'ticks': tick + 1,
        'collided': bool(sim.collided),
        'plans': n_plan,
        'samples': n_sample,
        'no_target': n_no_target,
        'cmds': cmds,
        'end_xyh': [round(sim.x, 1), round(sim.y, 1), round(math.degrees(sim.h), 1)],
    }
    return obs_list, act_list, stats


def parse_range(s: str) -> List[int]:
    a, b = s.split(':')
    return list(range(int(a), int(b)))


def collect_split(scenes: List[int], max_ticks: int, cfg: SimConfig,
                  tag: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, Dict]:
    obs_all: List[List[float]] = []
    act_all: List[int] = []
    scene_all: List[int] = []
    step_all: List[int] = []
    stats_all: List[Dict] = []
    t0 = time.time()
    for i, seed in enumerate(scenes):
        obs, act, st = rollout_episode(seed, max_ticks, cfg, collect=True)
        for k, (o, a) in enumerate(zip(obs, act)):
            obs_all.append(o)
            act_all.append(a)
            scene_all.append(seed)
            step_all.append(k)
        stats_all.append(st)
        if (i + 1) % 25 == 0 or i + 1 == len(scenes):
            print(f'[{tag}] {i + 1}/{len(scenes)} scenes, samples={len(obs_all)}, '
                  f'collided={sum(1 for x in stats_all if x["collided"])}, '
                  f'{time.time() - t0:.1f}s', flush=True)
    obs_arr = np.asarray(obs_all, dtype=np.float32).reshape(-1, 35)
    act_arr = np.asarray(act_all, dtype=np.int32)
    scene_arr = np.asarray(scene_all, dtype=np.int32)
    step_arr = np.asarray(step_all, dtype=np.int32)
    summary = {
        'scenes': len(scenes),
        'samples': int(len(act_arr)),
        'collided': int(sum(1 for x in stats_all if x['collided'])),
        'action_counts': {ACTION_CMDS[k]: int((act_arr == k).sum()) for k in range(4)},
        'ticks_total': int(sum(x['ticks'] for x in stats_all)),
        'no_target_plans': int(sum(x['no_target'] for x in stats_all)),
    }
    return obs_arr, act_arr, scene_arr, step_arr, {'summary': summary, 'episodes': stats_all}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='data/sim_astar_v1')
    ap.add_argument('--train-scenes', default='0:300')
    ap.add_argument('--val-scenes', default='1000:1050')
    ap.add_argument('--test-scenes', default='2000:2050')
    ap.add_argument('--max-ticks', type=int, default=500)
    ap.add_argument('--v-cm-s', type=float, default=22.0)
    ap.add_argument('--omega-deg-s', type=float, default=55.0)
    ap.add_argument('--noise-cm', type=float, default=0.0)
    args = ap.parse_args()

    cfg = SimConfig(v_cm_s=args.v_cm_s, omega_deg_s=args.omega_deg_s, noise_cm=args.noise_cm)
    out = args.out
    os.makedirs(out, exist_ok=True)
    now = time.strftime('%Y-%m-%d %H:%M:%S')

    meta: Dict = {
        'dataset': 'sim_astar_v1',
        'feature_version': FEATURE_VERSION,
        'obs_dim': 35,
        'action_space': ACTION_CMDS,
        'created': now,
        'sim_cfg': vars(cfg),
        'tick_ms': AI_TICK_MS,
        'scan': {'angles': '0..180 step 15', 'max_cm': 300, 'step_ticks': 2},
        'splits': {},
    }
    for tag, rng_s in (('train', args.train_scenes), ('val', args.val_scenes), ('test', args.test_scenes)):
        scenes = parse_range(rng_s)
        obs, act, sc, stp, extra = collect_split(scenes, args.max_ticks, cfg, tag)
        np.savez_compressed(os.path.join(out, tag + '.npz'),
                            obs=obs, action=act, scene_id=sc, step=stp)
        meta['splits'][tag] = extra['summary']
        meta[tag + '_seeds'] = [scenes[0], scenes[-1]]
        print(f'[{tag}] saved {obs.shape[0]} samples -> {out}/{tag}.npz', flush=True)

    with open(os.path.join(out, 'dataset_meta.json'), 'w', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print('dataset_meta.json written')


if __name__ == '__main__':
    main()
