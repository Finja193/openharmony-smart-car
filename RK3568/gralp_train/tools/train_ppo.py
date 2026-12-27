"""P1：GRALP PPO 微调（离散版）。

- 网络：BC 的 MLP（35->128->128->4 logits）+ 共享 trunk 的 value head(128->1)
  （对应 GRALP policy.py 的 encoder + 策略头/价值头结构，头从 Gaussian 改 Categorical）。
- 环境：与采集一致的 13 方向/181°/300cm 增量扫描仿真；每 0.4s 决策一次。
- 奖励：目标进度 + 存活/碰撞惩罚 + 控制平滑性（交接文档 §6.3 P1 要求）。
- 采用 PPO-clip + GAE，从 BC 权重初始化。

用法:
  python tools/train_ppo.py --bc-ckpt runs/bc_v1/model.pt --out runs/ppo_v1 --iters 120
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
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from env.astar import dense_scan, target as astar_target  # noqa: E402
from env.obs import ACTION_CMDS, build_obs  # noqa: E402
from env.sim import Sim, SimConfig  # noqa: E402

DECISION_TICKS = 2
DECISION_MS = 200 * DECISION_TICKS


class ActorCritic(nn.Module):
    def __init__(self, in_dim: int = 35, hidden: int = 128, out_dim: int = 4) -> None:
        super().__init__()
        self.fc1 = nn.Linear(in_dim, hidden)
        self.fc2 = nn.Linear(hidden, hidden)
        self.pi = nn.Linear(hidden, out_dim)
        self.v = nn.Linear(hidden, 1)

    def forward(self, x: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        h = torch.relu(self.fc1(x))
        h = torch.relu(self.fc2(h))
        return self.pi(h), self.v(h).squeeze(-1)

    def load_bc(self, ckpt_path: str) -> None:
        ck = torch.load(ckpt_path, map_location='cpu', weights_only=False)
        sd = ck['state_dict']
        with torch.no_grad():
            self.fc1.weight.copy_(sd['fc1.weight'])
            self.fc1.bias.copy_(sd['fc1.bias'])
            self.fc2.weight.copy_(sd['fc2.weight'])
            self.fc2.bias.copy_(sd['fc2.bias'])
            self.pi.weight.copy_(sd['fc3.weight'])  # type: ignore[index]
            self.pi.bias.copy_(sd['fc3.bias'])      # type: ignore[index]


class GoalEpisode:
    """单场景 PPO 回合：局部目标固定为首次决策时 A* 目标点（世界坐标）。"""

    def __init__(self, seed: int, cfg: SimConfig, max_decisions: int = 150) -> None:
        self.sim = Sim(seed, cfg)
        self.sim.reset(seed)
        self.seed = seed
        self.cfg = cfg
        self.max_decisions = max_decisions
        self.goal_w: Optional[Tuple[float, float]] = None
        self.decisions = 0
        self.prev_act = -1
        self.done = True
        self.success = False

    def _body_to_world(self, bx: float, by: float) -> Tuple[float, float]:
        fx, fy = self.sim.forward()
        rx, ry = self.sim.right()
        return self.sim.x + bx * rx + by * fx, self.sim.y + bx * ry + by * fy

    def _step_sub(self, cmd: str) -> None:
        sim = self.sim
        ang = sim.tick_scan()
        if ang is not None:
            sim.map_last_real_ms = sim.time_ms
            sim.map_real_serial += 1
        sim.last_cmd = cmd
        sim.apply_motion(cmd)
        sim.advance(200)

    def reset(self) -> Optional[List[float]]:
        # 重新开一局（同一 seed 下换一个偏移 seed 场景以增加多样性由调用方处理）
        self.sim = Sim(self.seed, self.cfg)
        self.sim.reset(self.seed)
        self.goal_w = None
        self.decisions = 0
        self.prev_act = -1
        self.done = False
        self.success = False
        return self._decision_obs()

    def _decision_obs(self) -> Optional[List[float]]:
        sim = self.sim
        dense = dense_scan(sim.map_dist)
        known = sum(1 for v in dense if v > 0)
        tgt = astar_target(dense)
        if known < 46 or len(tgt) < 4:
            self.done = True
            return None
        if self.goal_w is None:
            self.goal_w = self._body_to_world(tgt[2], tgt[3])
        prev_cmd = ACTION_CMDS[self.prev_act] if self.prev_act >= 0 else None
        prev_age = DECISION_MS if self.prev_act >= 0 else 0
        map_age = max(0, sim.time_ms - sim.map_last_real_ms) if sim.map_last_real_ms >= 0 else 0
        return build_obs(dense, tgt, prev_cmd, prev_age, map_age)

    def step(self, action_idx: int) -> Tuple[Optional[List[float]], float, bool, bool, Dict]:
        """执行动作（保持 2 ticks），返回 (next_obs, reward, done, truncated, info)。"""
        cmd = ACTION_CMDS[action_idx]
        sim = self.sim
        d0 = math.hypot(sim.x - self.goal_w[0], sim.y - self.goal_w[1]) if self.goal_w else 0.0
        for _ in range(DECISION_TICKS):
            self._step_sub(cmd)
            if sim.collided:
                break
        d1 = math.hypot(sim.x - self.goal_w[0], sim.y - self.goal_w[1]) if self.goal_w else 0.0
        progress = d0 - d1
        rew = 0.02 * progress - 0.05
        if self.prev_act != -1 and self.prev_act != action_idx:
            rew -= 0.02
        if sim.collided:
            rew -= 2.0
            self.done = True
            return None, rew, True, False, {'collided': True}
        if self.goal_w is not None and d1 < 30.0:
            rew += 5.0
            self.success = True
            self.done = True
            return None, rew, True, False, {'success': True}
        self.decisions += 1
        self.prev_act = action_idx
        if self.decisions >= self.max_decisions:
            self.done = True
            return None, rew, True, True, {}
        nxt = self._decision_obs()
        if nxt is None:
            return None, rew, True, True, {}
        return nxt, rew, False, False, {}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--bc-ckpt', default='runs/bc_v1/model.pt')
    ap.add_argument('--out', default='runs/ppo_v1')
    ap.add_argument('--iters', type=int, default=120)
    ap.add_argument('--n-envs', type=int, default=24)
    ap.add_argument('--horizon', type=int, default=64)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--gamma', type=float, default=0.99)
    ap.add_argument('--lam', type=float, default=0.95)
    ap.add_argument('--clip', type=float, default=0.2)
    ap.add_argument('--entropy', type=float, default=0.01)
    ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--mb', type=int, default=256)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--base-scene', type=int, default=5000)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    print('device', device, flush=True)
    os.makedirs(args.out, exist_ok=True)

    model = ActorCritic().to(device)
    if args.bc_ckpt and os.path.exists(args.bc_ckpt):
        model.load_bc(args.bc_ckpt)
        print('initialized from BC:', args.bc_ckpt, flush=True)
    opt = torch.optim.Adam(model.parameters(), lr=args.lr, eps=1e-5)

    cfg = SimConfig()
    envs = [GoalEpisode(args.base_scene + i, cfg) for i in range(args.n_envs)]
    seed_counter = args.base_scene + args.n_envs

    cur_obs: List[Optional[List[float]]] = []
    ep_ret = [0.0] * args.n_envs
    ep_len = [0] * args.n_envs
    recent_rets: List[float] = []
    recent_len: List[int] = []
    successes = 0
    finished = 0
    collided = 0

    for i, e in enumerate(envs):
        o = e.reset()
        while o is None:
            seed_counter += 1
            envs[i] = GoalEpisode(seed_counter, cfg)
            o = envs[i].reset()
        cur_obs.append(o)

    for it in range(1, args.iters + 1):
        obs_buf, act_buf, logp_buf, rew_buf, done_buf, val_buf = [], [], [], [], [], []
        for t in range(args.horizon):
            with torch.no_grad():
                x = torch.tensor([o if o is not None else [0.0] * 35 for o in cur_obs],
                                 dtype=torch.float32, device=device)
                logits, val = model(x)
                dist = torch.distributions.Categorical(logits=logits)
                act = dist.sample()
                logp = dist.log_prob(act)
            act_np = act.cpu().numpy()
            for i in range(args.n_envs):
                e = envs[i]
                o = cur_obs[i]
                if o is None or e.done:
                    obs_buf.append([0.0] * 35); act_buf.append(0); logp_buf.append(0.0)
                    rew_buf.append(0.0); done_buf.append(True); val_buf.append(0.0)
                    continue
                # 用真实 prev_action / ages 重建观测尾部（与部署一致）
                ek = e
                nxt, r, done, trunc, info = ek.step(int(act_np[i]))
                # 规范化 obs 尾部
                obs_buf.append(o)
                act_buf.append(int(act_np[i]))
                logp_buf.append(float(logp[i]))
                rew_buf.append(float(r))
                done_buf.append(bool(done))
                val_buf.append(float(val[i]))
                ep_ret[i] += r
                ep_len[i] += 1
                if done:
                    recent_rets.append(ep_ret[i]); recent_len.append(ep_len[i])
                    finished += 1
                    if info.get('success'):
                        successes += 1
                    if info.get('collided'):
                        collided += 1
                    seed_counter += 1
                    envs[i] = GoalEpisode(seed_counter, cfg)
                    nxt = envs[i].reset()
                    while nxt is None:
                        seed_counter += 1
                        envs[i] = GoalEpisode(seed_counter, cfg)
                        nxt = envs[i].reset()
                    cur_obs[i] = nxt
                    ep_ret[i] = 0.0
                    ep_len[i] = 0
                else:
                    cur_obs[i] = nxt
        # bootstrap values
        with torch.no_grad():
            x = torch.tensor([o if o is not None else [0.0] * 35 for o in cur_obs],
                             dtype=torch.float32, device=device)
            _, last_val = model(x)
            last_val = last_val.cpu().numpy()

        # 展平: 每 env horizon 步
        obs_arr = np.asarray(obs_buf, dtype=np.float32).reshape(args.horizon, args.n_envs, 35)
        act_arr = np.asarray(act_buf, dtype=np.int64).reshape(args.horizon, args.n_envs)
        logp_arr = np.asarray(logp_buf, dtype=np.float32).reshape(args.horizon, args.n_envs)
        rew_arr = np.asarray(rew_buf, dtype=np.float32).reshape(args.horizon, args.n_envs)
        done_arr = np.asarray(done_buf, dtype=np.float32).reshape(args.horizon, args.n_envs)
        val_arr = np.asarray(val_buf, dtype=np.float32).reshape(args.horizon, args.n_envs)

        adv = np.zeros_like(rew_arr)
        last_gae = np.zeros(args.n_envs, dtype=np.float32)
        for t in range(args.horizon - 1, -1, -1):
            next_val = last_val if t == args.horizon - 1 else val_arr[t + 1]
            nonterminal = 1.0 - done_arr[t]
            delta = rew_arr[t] + args.gamma * next_val * nonterminal - val_arr[t]
            last_gae = delta + args.gamma * args.lam * nonterminal * last_gae
            adv[t] = last_gae
        ret = adv + val_arr

        b_obs = torch.tensor(obs_arr.reshape(-1, 35), device=device)
        b_act = torch.tensor(act_arr.reshape(-1), device=device)
        b_logp = torch.tensor(logp_arr.reshape(-1), device=device)
        b_adv = torch.tensor(adv.reshape(-1), device=device)
        b_ret = torch.tensor(ret.reshape(-1), device=device)
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)

        n = b_obs.shape[0]
        for ep in range(args.epochs):
            perm = torch.randperm(n, device=device)
            for i in range(0, n, args.mb):
                idx = perm[i:i + args.mb]
                logits, v = model(b_obs[idx])
                dist = torch.distributions.Categorical(logits=logits)
                logp = dist.log_prob(b_act[idx])
                ratio = torch.exp(logp - b_logp[idx])
                s1 = ratio * b_adv[idx]
                s2 = torch.clamp(ratio, 1 - args.clip, 1 + args.clip) * b_adv[idx]
                pg_loss = -torch.min(s1, s2).mean()
                v_loss = 0.5 * ((v - b_ret[idx]) ** 2).mean()
                ent = dist.entropy().mean()
                loss = pg_loss + 0.5 * v_loss - args.entropy * ent
                opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(model.parameters(), 0.5)
                opt.step()

        if it % 10 == 0 or it == 1:
            mr = float(np.mean(recent_rets[-50:])) if recent_rets else 0.0
            ml = float(np.mean(recent_len[-50:])) if recent_len else 0.0
            print(f'it {it:3d} mean_ret {mr:.2f} mean_len {ml:.1f} success {successes}/{finished} '
                  f'collided {collided}/{finished}', flush=True)
            recent_rets.clear(); recent_len.clear()

    # 保存 PPO 权重（保持 fc1/fc2/fc3 命名以便 export_policy.py 通用）
    sd = model.state_dict()
    ckpt = {
        'arch': 'mlp', 'in_dim': 35, 'hidden': 128, 'out_dim': 4,
        'feature_version': 'obs35-v1',
        'state_dict': {
            'fc1.weight': sd['fc1.weight'].cpu(), 'fc1.bias': sd['fc1.bias'].cpu(),
            'fc2.weight': sd['fc2.weight'].cpu(), 'fc2.bias': sd['fc2.bias'].cpu(),
            'fc3.weight': sd['pi.weight'].cpu(), 'fc3.bias': sd['pi.bias'].cpu(),
            'v.weight': sd['v.weight'].cpu(), 'v.bias': sd['v.bias'].cpu(),
        },
        'ppo_args': vars(args),
        'stats': {'successes': successes, 'finished': finished, 'collided': collided},
        'created': time.strftime('%Y-%m-%d %H:%M:%S'),
    }
    torch.save(ckpt, os.path.join(args.out, 'model.pt'))
    print('saved', os.path.join(args.out, 'model.pt'))


if __name__ == '__main__':
    main()
