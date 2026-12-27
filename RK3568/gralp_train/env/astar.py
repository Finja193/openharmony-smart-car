"""A* 教师：App 侧 aiDrivePlan / aiDriveTick 规则的 Python 复刻。

严格对应 rk3568_hap/entry/src/main/ets/pages/Index.ets 中的常量与逻辑
（GRALP 方案 §5、§6.2）。任何修改都必须同步 Index.ets 与 App 验收样例。
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

# ---- 与 App 完全一致的常量 ----
AI_GRID_RES_CM = 15
AI_GRID_W = 40
AI_GRID_H = 20
MAP_MAX_CM = 300.0
AI_CLEARANCE_CM = 20.0
AI_TARGET_MIN_CM = 60.0
AI_TARGET_MAX_CM = 150.0
AI_LOOKAHEAD_CM = 40.0
AI_FRONT_STOP_CM = 35.0
AI_STALE_MS = 1500
AI_CMD_HOLD_MS = 300
AI_HEARTBEAT_MS = 500
AI_TICK_MS = 200

# 动作类别: 0->'0' 前进, 1->'2' 左转, 2->'3' 右转, 3->'4' 停止
ACTION_CMDS = ['0', '2', '3', '4']
CMD_TO_ACTION = {'0': 0, '2': 1, '3': 2, '4': 3}


def dense_scan(map_dist: List[float]) -> List[float]:
    """复刻 aiDriveDenseScan(): 181 个整数角度, 相邻有效角差<=40 时线性插值。"""
    dense = [-1.0] * 181
    angles: List[int] = []
    dists: List[float] = []
    for deg in range(181):
        d = map_dist[deg] if deg < len(map_dist) else -1.0
        if d > 0:
            angles.append(deg)
            dists.append(d)
    for i, a in enumerate(angles):
        dense[a] = dists[i]
        if i + 1 < len(angles) and angles[i + 1] - angles[i] <= 40:
            a0, a1 = angles[i], angles[i + 1]
            d0, d1 = dists[i], dists[i + 1]
            for a_deg in range(a0 + 1, a1):
                dense[a_deg] = d0 + (d1 - d0) * ((a_deg - a0) / (a1 - a0))
    return dense


def cell_x(ix: int) -> float:
    return -AI_GRID_RES_CM * AI_GRID_W / 2 + (ix + 0.5) * AI_GRID_RES_CM


def cell_y(iy: int) -> float:
    return (iy + 0.5) * AI_GRID_RES_CM


def build_grid(dense: List[float]) -> List[int]:
    grid: List[int] = []
    for iy in range(AI_GRID_H):
        y = cell_y(iy)
        for ix in range(AI_GRID_W):
            x = cell_x(ix)
            r = math.sqrt(x * x + y * y)
            if r > MAP_MAX_CM:
                grid.append(0)
                continue
            deg = math.degrees(math.atan2(y, -x))
            if deg < 0:
                deg = 0
            if deg > 180:
                deg = 180
            di = int(round(deg))
            lim = dense[di]
            if lim > 0 and r <= lim - AI_CLEARANCE_CM:
                grid.append(1)
            else:
                grid.append(0)
    return grid


def nearest_free_cell(grid: List[int], x: float, y: float, radius_cm: float) -> int:
    best = -1
    best_d2 = radius_cm * radius_cm + 1
    for iy in range(AI_GRID_H):
        for ix in range(AI_GRID_W):
            idx = iy * AI_GRID_W + ix
            if grid[idx] != 1:
                continue
            dx = cell_x(ix) - x
            dy = cell_y(iy) - y
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best = idx
    return best


def target(dense: List[float]) -> List[float]:
    """复刻 aiDriveTarget(): 返回 [deg, dist, gx, gy] 或 []。"""
    best_score = -1e9
    best_deg = -1
    best_dist = 0.0
    for deg in range(30, 151):
        d = dense[deg]
        if d <= 0:
            continue
        free = d - AI_CLEARANCE_CM
        if free < AI_TARGET_MIN_CM:
            continue
        td = min(free, AI_TARGET_MAX_CM)
        score = td - abs(deg - 90) * 0.35
        if score > best_score:
            best_score = score
            best_deg = deg
            best_dist = td
    if best_deg < 0:
        return []
    rad = best_deg * math.pi / 180
    return [float(best_deg), float(best_dist), -best_dist * math.cos(rad), best_dist * math.sin(rad)]


DIR_X = [-1, 0, 1, -1, 1, -1, 0, 1]
DIR_Y = [-1, -1, -1, 0, 0, 1, 1, 1]


def find_path(grid: List[int], start: int, goal: int) -> List[int]:
    total = AI_GRID_W * AI_GRID_H
    if grid[start] != 1 or grid[goal] != 1:
        return []
    g = [1e9] * total
    parent = [-1] * total
    closed = [False] * total
    g[start] = 0.0
    open_list = [start]
    goal_x = goal % AI_GRID_W
    goal_y = goal // AI_GRID_W
    while open_list:
        best_idx = 0
        best_f = 1e18
        for i, node in enumerate(open_list):
            nx = node % AI_GRID_W
            ny = node // AI_GRID_W
            hx = nx - goal_x
            hy = ny - goal_y
            f = g[node] + math.sqrt(hx * hx + hy * hy) * AI_GRID_RES_CM
            if f < best_f:
                best_f = f
                best_idx = i
        cur = open_list.pop(best_idx)
        if cur == goal:
            path = []
            p = cur
            while p >= 0:
                path.append(p)
                p = parent[p]
            path.reverse()
            return path
        if closed[cur]:
            continue
        closed[cur] = True
        cx = cur % AI_GRID_W
        cy = cur // AI_GRID_W
        for k in range(8):
            nx = cx + DIR_X[k]
            ny = cy + DIR_Y[k]
            if nx < 0 or nx >= AI_GRID_W or ny < 0 or ny >= AI_GRID_H:
                continue
            ni = ny * AI_GRID_W + nx
            if grid[ni] != 1 or closed[ni]:
                continue
            if DIR_X[k] != 0 and DIR_Y[k] != 0:
                if grid[cy * AI_GRID_W + nx] != 1 or grid[ny * AI_GRID_W + cx] != 1:
                    continue
            step = AI_GRID_RES_CM * 1.41421356 if (DIR_X[k] != 0 and DIR_Y[k] != 0) else AI_GRID_RES_CM
            ng = g[cur] + step
            if ng < g[ni]:
                g[ni] = ng
                parent[ni] = cur
                if ni not in open_list:
                    open_list.append(ni)
    return []


def command_for_path(xs: List[float], ys: List[float]) -> str:
    if len(xs) < 2:
        return '4'
    look_x = 0.0
    look_y = 0.0
    found = False
    for i in range(len(xs)):
        r = math.sqrt(xs[i] * xs[i] + ys[i] * ys[i])
        if r >= AI_LOOKAHEAD_CM:
            look_x = xs[i]
            look_y = ys[i]
            found = True
            break
    if not found:
        look_x = xs[-1]
        look_y = ys[-1]
    heading = math.degrees(math.atan2(look_x, look_y))
    if heading < -25:
        return '2'
    if heading > 25:
        return '3'
    return '0'


class PlanResult:
    __slots__ = ('ok', 'cmd', 'reason', 'target', 'path_x', 'path_y', 'dense', 'known')

    def __init__(self) -> None:
        self.ok = False
        self.cmd = '4'
        self.reason = ''
        self.target: List[float] = []
        self.path_x: List[float] = []
        self.path_y: List[float] = []
        self.dense: List[float] = []
        self.known = 0


def plan_astar(dense: List[float]) -> PlanResult:
    """复刻 aiDrivePlan(): 成功返回 cmd/path/target，失败按 App 规则给出 '4' 与原因。"""
    r = PlanResult()
    r.dense = dense
    known = 0
    for i in range(181):
        if dense[i] > 0:
            known += 1
    r.known = known
    tgt = target(dense)
    r.target = tgt
    if known < 46:
        r.reason = 'AI 暂停：地图覆盖不足'
        return r
    grid = build_grid(dense)
    start = nearest_free_cell(grid, 0, 0, 30)
    if start < 0:
        r.reason = 'AI 暂停：车辆周围空间不足'
        return r
    if len(tgt) < 4:
        r.reason = 'AI 暂停：前方无安全目标'
        return r
    goal = nearest_free_cell(grid, tgt[2], tgt[3], 45)
    if goal < 0:
        r.reason = 'AI 暂停：目标不可达'
        return r
    if goal == start:
        r.reason = 'AI 暂停：目标过近'
        return r
    path = find_path(grid, start, goal)
    if len(path) < 2:
        r.reason = 'AI 暂停：找不到安全路径'
        return r
    front_min = 1e9
    front_ok = True
    for deg in range(75, 106):
        d = dense[deg]
        if d <= 0:
            front_ok = False
            break
        if d < front_min:
            front_min = d
    if not front_ok or front_min < AI_FRONT_STOP_CM:
        r.reason = 'AI 暂停：前方空间不足'
        return r
    xs = []
    ys = []
    for idx in path:
        ix = idx % AI_GRID_W
        iy = idx // AI_GRID_W
        xs.append(cell_x(ix))
        ys.append(cell_y(iy))
    cmd = command_for_path(xs, ys)
    if cmd == '4':
        r.reason = 'AI 暂停：无可执行方向'
        return r
    r.ok = True
    r.cmd = cmd
    r.path_x = xs
    r.path_y = ys
    r.reason = ''
    return r
