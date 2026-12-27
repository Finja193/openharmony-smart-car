"""评测：离线 BC 指标 + 闭环仿真对比（A* 教师 vs 导出策略）+ 固定样例输出。

用法:
  python tools/eval_report.py --data data/sim_astar_v1 --ckpt runs/bc_v1/model.pt \
      --policy exported/gralp_discrete_v1 --out reports --test-scenes 2000:2050
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from env.astar import (ACTION_CMDS, AI_CMD_HOLD_MS, AI_STALE_MS, AI_TICK_MS,  # noqa: E402
                       CMD_TO_ACTION, dense_scan, plan_astar)
from env.obs import FEATURE_VERSION, build_obs  # noqa: E402
from env.sim import Sim, SimConfig  # noqa: E402


class PolicyRef:
    """policy_v1.json 的纯 numpy 参考实现（用于 Python/ArkTS 一致性对比）。"""

    def __init__(self, policy_dir: str) -> None:
        with open(os.path.join(policy_dir, 'policy_v1.json'), encoding='utf-8') as f:
            self.policy = json.load(f)
        with open(os.path.join(policy_dir, 'meta.json'), encoding='utf-8') as f:
            self.meta = json.load(f)
        self.layers = []
        for l in self.policy['layers']:
            self.layers.append((np.asarray(l['W'], dtype=np.float64),
                                np.asarray(l['b'], dtype=np.float64)))
        self.fingerprint = self._fingerprint()

    def _fingerprint(self) -> int:
        acc = 2166136261
        for _, (W, b) in enumerate(self.layers):
            for v in W.flatten().tolist():
                acc = ((acc ^ (int(math.floor(v * 1e5 + 0.5)) & 0xFFFFFFFF)) * 16777619) & 0xFFFFFFFF
            for v in b.tolist():
                acc = ((acc ^ (int(math.floor(v * 1e5 + 0.5)) & 0xFFFFFFFF)) * 16777619) & 0xFFFFFFFF
        return acc

    def infer(self, obs: List[float]) -> List[float]:
        x = np.asarray(obs, dtype=np.float64)
        for i, (W, b) in enumerate(self.layers):
            x = x @ W.T + b
            if i < len(self.layers) - 1:
                x = np.maximum(x, 0.0)
        # softmax
        e = np.exp(x - x.max())
        return (e / e.sum()).tolist()


def closed_loop(scene_seeds: List[int], controller: str, policy: Optional[PolicyRef],
                cfg: SimConfig, max_ticks: int = 400, conf_thr: float = 0.5) -> Dict:
    """闭环仿真（与 collect_dataset 相同的仿真与发送时序）。controller: 'astar' | 'model'."""
    rows = []
    for seed in scene_seeds:
        sim = Sim(seed, cfg)
        sim.reset(seed)
        last_cmd = '4'
        last_cmd_at = 0
        last_plan_serial = -1
        desired = '4'
        px, py = 0.0, 0.0
        stationary = 0
        path_len = 0.0
        cmds = {'0': 0, '2': 0, '3': 0, '4': 0}
        lo_conf = 0
        agree = 0
        agree_n = 0
        t0 = time.time()
        for tick in range(max_ticks):
            now = sim.time_ms
            ang = sim.tick_scan()
            if ang is not None:
                sim.map_last_real_ms = now
                sim.map_real_serial += 1
            fresh = (sim.map_last_real_ms >= 0 and now - sim.map_last_real_ms <= AI_STALE_MS)
            if fresh and sim.map_real_serial != last_plan_serial:
                last_plan_serial = sim.map_real_serial
                dense = dense_scan(sim.map_dist)
                t_res = plan_astar(dense)
                tgt = t_res.target
                t_cmd = t_res.cmd if t_res.ok else '4'
                if controller == 'astar' or tgt is None or len(tgt) < 4 or policy is None:
                    desired = t_cmd
                else:
                    obs = build_obs(dense, tgt, sim.last_cmd,
                                    now - last_cmd_at if sim.last_cmd else 0,
                                    now - sim.map_last_real_ms)
                    probs = policy.infer(obs)
                    k = int(np.argmax(probs))
                    if probs[k] < conf_thr:
                        lo_conf += 1
                        desired = '4'
                    else:
                        desired = ACTION_CMDS[k]
                    agree_n += 1
                    if desired == t_cmd:
                        agree += 1
            can_change = (desired != last_cmd
                          and (desired == '4' or last_cmd == '4' or last_cmd == ''
                               or now - last_cmd_at >= AI_CMD_HOLD_MS))
            heartbeat = last_cmd != '' and now - last_cmd_at >= 500
            if can_change or heartbeat:
                if desired != last_cmd:
                    cmds[desired] = cmds.get(desired, 0) + 1
                last_cmd = desired
                last_cmd_at = now
                sim.last_cmd = desired
                sim.last_cmd_at_ms = now
            else:
                sim.last_cmd = sim.last_cmd or '4'
            nx, ny = sim.x, sim.y
            sim.apply_motion(last_cmd)
            path_len += math.hypot(sim.x - nx, sim.y - ny)
            sim.advance(AI_TICK_MS)
            if sim.collided:
                break
            if abs(sim.x - px) < 0.05 and abs(sim.y - py) < 0.05 and tick > 40:
                stationary += 1
                if stationary >= 12:
                    break
            else:
                stationary = 0
            px, py = sim.x, sim.y
        elapsed = time.time() - t0
        n_cmd = max(sum(cmds.values()), 1)
        rows.append({
            'seed': seed, 'ticks': tick + 1, 'collided': bool(sim.collided),
            'travel_cm': round(path_len, 1), 'final_y': round(sim.y, 1),
            'cmds': cmds, 'low_conf': lo_conf,
            'agree': agree, 'agree_n': agree_n,
            'sim_time_realtime_x': round((tick + 1) * AI_TICK_MS / 1000.0 / max(elapsed, 1e-6), 1),
        })
    n = len(rows)
    agg = {
        'scenes': n,
        'collision_rate': round(sum(1 for r in rows if r['collided']) / n, 4),
        'mean_ticks': round(sum(r['ticks'] for r in rows) / n, 1),
        'mean_travel_cm': round(sum(r['travel_cm'] for r in rows) / n, 1),
        'mean_final_y': round(sum(r['final_y'] for r in rows) / n, 1),
        'low_conf_total': sum(r['low_conf'] for r in rows),
        'agree_total': sum(r['agree'] for r in rows),
        'agree_n_total': sum(r['agree_n'] for r in rows),
        'agree_rate': round(sum(r['agree'] for r in rows) / max(sum(r['agree_n'] for r in rows), 1), 4),
        'cmd_totals': {c: sum(r['cmds'].get(c, 0) for r in rows) for c in ('0', '2', '3', '4')},
    }
    return {'agg': agg, 'rows': rows}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='data/sim_astar_v1')
    ap.add_argument('--ckpt', default='')
    ap.add_argument('--policy', default='exported/gralp_discrete_v1')
    ap.add_argument('--out', default='reports')
    ap.add_argument('--test-scenes', default='2000:2050')
    ap.add_argument('--max-ticks', type=int, default=400)
    ap.add_argument('--conf', type=float, default=0.5)
    ap.add_argument('--sim-cfg-json', default='')
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    cfg = SimConfig()
    if args.sim_cfg_json:
        for k, v in json.loads(args.sim_cfg_json).items():
            setattr(cfg, k, v)
    d = np.load(os.path.join(args.data, 'test.npz'))
    yte = d['action']
    pol = PolicyRef(args.policy)
    print('policy fingerprint', pol.fingerprint, 'meta', pol.meta['weights_fingerprint'])
    assert pol.fingerprint == pol.meta['weights_fingerprint'], '指纹不一致'

    # 离线：用 numpy 参考实现评估 test.npz
    preds = []
    t0 = time.time()
    for o in d['obs']:
        p = pol.infer(o.tolist())
        preds.append(int(np.argmax(p)))
    preds = np.asarray(preds)
    off_acc = float((preds == yte).mean()) if len(yte) else 0.0
    conf = np.zeros((4, 4), dtype=int)
    for t, p in zip(yte.tolist(), preds.tolist()):
        conf[t, p] += 1
    names = ['forward', 'left', 'right', 'stop']
    per = {}
    for i in range(4):
        tp = int(conf[i, i])
        per[names[i]] = {
            'precision': round(tp / max(int(conf[:, i].sum()), 1), 4),
            'recall': round(tp / max(int(conf[i].sum()), 1), 4),
            'support': int(conf[i].sum()),
        }
    print('offline test acc', round(off_acc, 4), 'confusion', conf.tolist())
    print('per-class', per)

    a, b = args.test_scenes.split(':')
    seeds = list(range(int(a), int(b)))
    print('closed-loop: astar teacher ...', flush=True)
    r_astar = closed_loop(seeds, 'astar', None, cfg, args.max_ticks)
    print('  astar agg', json.dumps(r_astar['agg'], ensure_ascii=False), flush=True)
    print('closed-loop: model ...', flush=True)
    r_model = closed_loop(seeds, 'model', pol, cfg, args.max_ticks, args.conf)
    print('  model agg', json.dumps(r_model['agg'], ensure_ascii=False), flush=True)

    # 固定样例（Python 端参考输出，供 ArkTS 一致性校验）
    fixed_obs = d['obs'][:12].astype(np.float64).tolist()
    fixed_out = [pol.infer(o) for o in fixed_obs]
    with open(os.path.join(args.out, 'fixed_cases.json'), 'w', encoding='utf-8') as f:
        json.dump({'feature_version': FEATURE_VERSION, 'obs': fixed_obs, 'probs': fixed_out}, f)

    report = {
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'policy_meta': pol.meta,
        'offline_test': {'acc': round(off_acc, 4), 'per_class': per, 'confusion': conf.tolist(),
                         'n': int(len(yte)), 'numpy_eval_ms': round((time.time() - t0) * 1000, 1)},
        'closed_loop': {'astar': r_astar['agg'], 'model': r_model['agg']},
        'closed_loop_rows': {'astar': r_astar['rows'], 'model': r_model['rows']},
    }
    with open(os.path.join(args.out, 'eval_report.json'), 'w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print('report saved to', os.path.join(args.out, 'eval_report.json'))


if __name__ == '__main__':
    main()
