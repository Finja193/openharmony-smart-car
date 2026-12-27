"""导出 policy_v1.json + meta.json（GRALP 方案 §5.3 / §6.4）。

用法:
  python tools/export_policy.py --ckpt runs/bc_v1/model.pt --out exported/gralp_discrete_v1
"""
from __future__ import annotations

import argparse
import hashlib
import math
import json
import os
import time
from typing import Any, Dict, List

import torch


def fnv1a_weights(weights_flat_rounded: List[int]) -> int:
    """与 ArkTS 端一致的 32bit FNV-1a 指纹（对 round(w*1e5) 的 int 序列）。"""
    acc = 2166136261
    for iv in weights_flat_rounded:
        acc = ((acc ^ (iv & 0xFFFFFFFF)) * 16777619) & 0xFFFFFFFF
    return acc


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', default='runs/bc_v1/model.pt')
    ap.add_argument('--out', default='exported/gralp_discrete_v1')
    ap.add_argument('--method', default='bc')
    ap.add_argument('--dataset', default='sim_astar_v1')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--confidence', type=float, default=0.5)
    args = ap.parse_args()

    ckpt = torch.load(args.ckpt, map_location='cpu', weights_only=False)
    sd = ckpt['state_dict']
    names = ['fc1.weight', 'fc1.bias', 'fc2.weight', 'fc2.bias', 'fc3.weight', 'fc3.bias']
    layers: List[Dict[str, Any]] = []
    fp: List[int] = []
    row_major: List[List[List[float]]] = []
    biases: List[List[float]] = []
    for k in range(3):
        W = sd[names[2 * k]].detach().cpu().numpy()
        b = sd[names[2 * k + 1]].detach().cpu().numpy()
        out_dim, in_dim = W.shape
        Wr = [[round(float(v), 6) for v in row] for row in W.tolist()]
        br = [round(float(v), 6) for v in b.tolist()]
        layers.append({'type': 'linear', 'in': int(in_dim), 'out': int(out_dim), 'W': Wr, 'b': br})
        row_major.append(Wr)
        biases.append(br)
        for row in Wr:
            for v in row:
                fp.append(int(math.floor(v * 1e5 + 0.5)))
        for v in br:
            fp.append(int(math.floor(v * 1e5 + 0.5)))

    fingerprint = fnv1a_weights(fp)
    policy = {
        'model_version': 'gralp_discrete_v1',
        'arch': 'mlp',
        'feature_version': 'obs35-v1',
        'input_dim': 35,
        'output_dim': 4,
        'activation': 'relu',
        'output_activation': 'softmax',
        'class_order': ['forward', 'left', 'right', 'stop'],
        'action_commands': ['0', '2', '3', '4'],
        'layers': layers,
    }
    weights_canon = json.dumps(layers, separators=(',', ':'), ensure_ascii=False)
    weights_sha256 = hashlib.sha256(weights_canon.encode('utf-8')).hexdigest()

    meta = {
        'model_version': 'gralp_discrete_v1',
        'feature_version': 'obs35-v1',
        'input_dim': 35,
        'action_names': ['forward', 'left', 'right', 'stop'],
        'action_commands': ['0', '2', '3', '4'],
        'ray_max_cm': 300,
        'goal_dist_max_cm': 150,
        'confidence_threshold': args.confidence,
        'weights_sha256': weights_sha256,
        'weights_fingerprint': fingerprint,
        'layer_shapes': [[l['in'], l['out']] for l in layers],
        'training': {
            'method': args.method,
            'dataset': args.dataset,
            'seed': args.seed,
            'ckpt': os.path.basename(args.ckpt),
        },
        'exported_at': time.strftime('%Y-%m-%d %H:%M:%S'),
        'notes': 'obs35-v1: 13 rays + 13 valid + goal sin/cos/dist + prev action one-hot(0/2/3/4) + prev_age + map_age; '
                 'actions 0/2/3/4 (never 1).',
    }

    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, 'policy_v1.json'), 'w', encoding='utf-8') as f:
        json.dump(policy, f, ensure_ascii=False, separators=(',', ':'))
    with open(os.path.join(args.out, 'meta.json'), 'w', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    sz = os.path.getsize(os.path.join(args.out, 'policy_v1.json'))
    print(f'exported policy_v1.json ({sz} bytes) + meta.json -> {args.out}')
    print('fingerprint', fingerprint, 'sha256', weights_sha256[:16])


if __name__ == '__main__':
    main()
