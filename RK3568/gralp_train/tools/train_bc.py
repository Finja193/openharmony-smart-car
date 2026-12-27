"""行为克隆（B0）：35 -> 128 -> 128 -> 4 logits 的离散 MLP。

用法:
  python tools/train_bc.py --data data/sim_astar_v1 --out runs/bc_v1 --epochs 60
"""
from __future__ import annotations

import argparse
import json
import os
import time
from typing import Dict, List

import numpy as np
import torch
import torch.nn as nn


class DiscreteMLP(nn.Module):
    """两层隐藏 MLP + 4 类 logits（与 ArkTS 端导出结构一致）。

    结构: Linear(35,128) -> ReLU -> Linear(128,128) -> ReLU -> Linear(128,4)
    """

    def __init__(self, in_dim: int = 35, hidden: int = 128, out_dim: int = 4) -> None:
        super().__init__()
        self.fc1 = nn.Linear(in_dim, hidden)
        self.fc2 = nn.Linear(hidden, hidden)
        self.fc3 = nn.Linear(hidden, out_dim)
        self.in_dim = in_dim
        self.hidden = hidden
        self.out_dim = out_dim

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = torch.relu(self.fc1(x))
        x = torch.relu(self.fc2(x))
        return self.fc3(x)


def load_split(path: str):
    d = np.load(path)
    return d['obs'].astype(np.float32), d['action'].astype(np.int64)


def confusion(y_true: np.ndarray, y_pred: np.ndarray, k: int = 4) -> List[List[int]]:
    m = [[0] * k for _ in range(k)]
    for t, p in zip(y_true.tolist(), y_pred.tolist()):
        m[t][p] += 1
    return m


def metrics_from_conf(m: List[List[int]]) -> Dict:
    k = len(m)
    total = sum(sum(r) for r in m)
    acc = sum(m[i][i] for i in range(k)) / max(total, 1)
    per = {}
    names = ['forward', 'left', 'right', 'stop']
    for i in range(k):
        tp = m[i][i]
        prec = tp / max(sum(m[r][i] for r in range(k)), 1)
        rec = tp / max(sum(m[i]), 1)
        per[names[i]] = {'precision': round(prec, 4), 'recall': round(rec, 4), 'support': sum(m[i])}
    return {'acc': round(acc, 4), 'per_class': per, 'confusion': m}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='data/sim_astar_v1')
    ap.add_argument('--out', default='runs/bc_v1')
    ap.add_argument('--epochs', type=int, default=60)
    ap.add_argument('--bs', type=int, default=256)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--hidden', type=int, default=128)
    ap.add_argument('--weighted', type=int, default=1, help='1=按类别频率倒数开方加权')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    os.makedirs(args.out, exist_ok=True)

    Xtr, ytr = load_split(os.path.join(args.data, 'train.npz'))
    Xva, yva = load_split(os.path.join(args.data, 'val.npz'))
    Xte, yte = load_split(os.path.join(args.data, 'test.npz'))
    print('sizes: train', len(ytr), 'val', len(yva), 'test', len(yte), 'device', device, flush=True)

    counts = np.bincount(ytr, minlength=4).astype(np.float64)
    if args.weighted:
        w = np.sqrt(counts.sum() / (4.0 * np.maximum(counts, 1.0)))
        w = w / w.mean()
    else:
        w = np.ones(4)
    print('class counts', counts.astype(int).tolist(), 'weights', np.round(w, 3).tolist(), flush=True)
    class_w = torch.tensor(w, dtype=torch.float32, device=device)

    model = DiscreteMLP(35, args.hidden, 4).to(device)
    opt = torch.optim.Adam(model.parameters(), lr=args.lr, weight_decay=1e-5)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs)
    lossf = nn.CrossEntropyLoss(weight=class_w)

    Xtr_t = torch.tensor(Xtr, device=device)
    ytr_t = torch.tensor(ytr, device=device)
    Xva_t = torch.tensor(Xva, device=device)
    n = len(ytr_t)
    best_acc = -1.0
    best_state = None
    t0 = time.time()
    for ep in range(1, args.epochs + 1):
        model.train()
        perm = torch.randperm(n, device=device)
        tot = 0.0
        for i in range(0, n, args.bs):
            idx = perm[i:i + args.bs]
            logits = model(Xtr_t[idx])
            loss = lossf(logits, ytr_t[idx])
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += float(loss) * len(idx)
        sched.step()
        model.eval()
        with torch.no_grad():
            pv = model(Xva_t).argmax(1).cpu().numpy()
        m = confusion(yva, pv)
        acc = metrics_from_conf(m)['acc']
        if acc > best_acc:
            best_acc = acc
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
        if ep % 10 == 0 or ep == 1 or ep == args.epochs:
            print(f'ep {ep:3d} loss {tot / n:.4f} val_acc {acc:.4f} (best {best_acc:.4f}) '
                  f'{time.time() - t0:.1f}s', flush=True)

    model.load_state_dict(best_state)
    model.eval()
    with torch.no_grad():
        pv = model(torch.tensor(Xva, device=device)).argmax(1).cpu().numpy()
        pt = model(torch.tensor(Xte, device=device)).argmax(1).cpu().numpy()
    val_m = metrics_from_conf(confusion(yva, pv))
    test_m = metrics_from_conf(confusion(yte, pt))
    print('VAL ', json.dumps(val_m, ensure_ascii=False))
    print('TEST', json.dumps(test_m, ensure_ascii=False))

    ckpt = {
        'arch': 'mlp', 'in_dim': 35, 'hidden': args.hidden, 'out_dim': 4,
        'feature_version': 'obs35-v1',
        'state_dict': best_state,
        'val_metrics': val_m, 'test_metrics': test_m,
        'train_args': vars(args), 'class_counts': counts.astype(int).tolist(),
        'class_weights': np.round(w, 4).tolist(),
        'epochs': args.epochs, 'seed': args.seed,
        'created': time.strftime('%Y-%m-%d %H:%M:%S'),
    }
    torch.save(ckpt, os.path.join(args.out, 'model.pt'))
    with open(os.path.join(args.out, 'metrics.json'), 'w', encoding='utf-8') as f:
        json.dump({'val': val_m, 'test': test_m, 'class_counts': counts.astype(int).tolist(),
                   'class_weights': np.round(w, 4).tolist()}, f, ensure_ascii=False, indent=2)
    print('saved', os.path.join(args.out, 'model.pt'))


if __name__ == '__main__':
    main()
