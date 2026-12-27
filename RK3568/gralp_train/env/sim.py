"""与 RK3568 小车一致的 2D 局部导航仿真环境。

- 世界坐标：x 向右，y 向前；机器人 h 为航向（从 +Y 顺时针，弧度）。
- 车体网格坐标与 App 一致：x_b 向右为正、y_b 向前为正；
  App 极角 deg：0°=左、90°=前、180°=右。
- 传感器：13 个方向 0,15,...,180°，最大 300 cm；每个 AI 周期更新一个角度（增量扫描），
  完整一圈约 5.2 s（13 * 0.4s），与实车舵机扫描+UDP 帧时序同量级。
- 命令：0 前进(v_cm_s)、2 左转(左边原地转，omega_deg_s)、3 右转、4 停止。
- 机器人半径 robot_r_cm；撞墙即碰撞终止。
"""
from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple

SCAN_DEGS = [0, 15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 165, 180]
SCAN_STEP_TICKS = 2          # 每 2 个 tick(0.2s)=0.4s 更新一个方向
TICK_MS = 200
MAP_MAX_CM = 300.0


class SimConfig:
    def __init__(self, v_cm_s: float = 22.0, omega_deg_s: float = 55.0,
                 robot_r_cm: float = 10.0, noise_cm: float = 0.0) -> None:
        self.v_cm_s = v_cm_s          # 前进速度（实车未实测，标定前取保守值）
        self.omega_deg_s = omega_deg_s  # 原地转向角速度
        self.robot_r_cm = robot_r_cm  # 车体半径（碰撞判定）
        self.noise_cm = noise_cm      # 距离噪声可选（训练默认 0）


Point = Tuple[float, float]
Seg = Tuple[float, float, float, float]   # x1,y1,x2,y2


def _rect_walls(cx: float, cy: float, w: float, h: float) -> List[Seg]:
    x0, x1 = cx - w / 2, cx + w / 2
    y0, y1 = cy - h / 2, cy + h / 2
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def _make_scene(rng: random.Random) -> List[Seg]:
    """随机场景（车初始在原点、航向 0，前向 +Y）。返回墙段列表。

    设计原则：场景整体在 300 cm 可探测范围内、前方一定有有效回波（否则 App 的
    A* 会一直暂停），并覆盖直行/绕障/过门/转弯/死路等决策形态。
    """
    walls: List[Seg] = []
    kind = rng.choice(['door_wall', 'door_wall', 'pillar_room', 'pillar_room',
                       'alley_obstacle', 'alley_obstacle', 'l_turn', 'l_turn', 'dead_end'])

    if kind == 'door_wall':
        # 走廊 + 前方一道带门洞的墙，需要找门过去
        half = rng.uniform(75.0, 115.0)
        y_wall = rng.uniform(170.0, 250.0)
        door_w = rng.uniform(70.0, 100.0)
        door_x0 = rng.uniform(-half + 12.0, half - door_w - 12.0)
        door_x1 = door_x0 + door_w
        end_y = min(560.0, y_wall + rng.uniform(170.0, 250.0))
        walls += [(-half, -120.0, -half, end_y), (half, -120.0, half, end_y)]
        if door_x0 > -half + 2:
            walls.append((-half, y_wall, door_x0, y_wall))
        if door_x1 < half - 2:
            walls.append((door_x1, y_wall, half, y_wall))
        walls.append((-half, end_y, half, end_y))
    elif kind == 'pillar_room':
        # 房间（四周墙均在 300 内）+ 前方柱/箱障碍
        hx = rng.uniform(170.0, 250.0)
        y0, y1 = -110.0, rng.uniform(230.0, 320.0)
        walls += [(-hx, y0, hx, y0), (hx, y0, hx, y1), (hx, y1, -hx, y1), (-hx, y1, -hx, y0)]
        n = rng.randint(1, 3)
        for _ in range(n):
            for _try in range(12):
                cx = rng.uniform(-hx + 45.0, hx - 45.0)
                cy = rng.uniform(110.0, y1 - 55.0)
                if math.hypot(cx, cy) < 75.0:
                    continue
                if rng.random() < 0.5:
                    w = rng.uniform(35.0, 75.0)
                    h = rng.uniform(35.0, 75.0)
                    walls += _rect_walls(cx, cy, w, h)
                else:
                    r = rng.uniform(12.0, 26.0)
                    k = 8
                    for a in range(k):
                        a1 = 2 * math.pi * a / k
                        a2 = 2 * math.pi * (a + 1) / k
                        walls.append((cx + r * math.cos(a1), cy + r * math.sin(a1),
                                      cx + r * math.cos(a2), cy + r * math.sin(a2)))
                break
    elif kind == 'alley_obstacle':
        # 走廊内放障碍箱/柱，必须绕行
        half = rng.uniform(60.0, 100.0)
        end_y = rng.uniform(280.0, 400.0)
        walls += [(-half, -120.0, -half, end_y), (half, -120.0, half, end_y),
                  (-half, end_y, half, end_y)]
        for _ in range(rng.randint(1, 2)):
            for _try in range(12):
                cy = rng.uniform(120.0, end_y - 60.0)
                side = rng.random() < 0.5
                w = rng.uniform(35.0, 60.0)
                cx = rng.uniform(-half + 15.0, half - 15.0)
                if abs(cx) < 25.0 and cy < 110.0:
                    continue
                walls += _rect_walls(cx, cy, w, w * rng.uniform(0.7, 1.4))
                break
    elif kind == 'l_turn':
        # 直走一段后向右拐的 L 形通道
        half = rng.uniform(55.0, 90.0)
        bend = rng.uniform(190.0, 260.0)
        far = rng.uniform(430.0, 520.0)
        walls += [(-half, -120.0, -half, bend + 2 * half),
                  (-half, bend + 2 * half, far, bend + 2 * half),   # 外侧墙（下边线）
                  (half, -120.0, half, bend + 2 * half),            # 内角右墙
                  (half, bend, far, bend)]                          # 内角横墙
        if rng.random() < 0.6:
            # 拐角尽头/障碍，保证 300 内有回波
            walls.append((far, bend, far, bend + 2 * half))
    else:  # dead_end 死路，应触发停车
        half = rng.uniform(55.0, 90.0)
        end_y = rng.uniform(160.0, 250.0)
        walls += [(-half, -120.0, -half, end_y), (half, -120.0, half, end_y),
                  (-half, end_y, half, end_y)]
    return walls


class Sim:
    def __init__(self, seed: int, cfg: Optional[SimConfig] = None) -> None:
        self.cfg = cfg or SimConfig()
        self.rng = random.Random(seed)
        self.scene_seed = seed
        self.walls: List[Seg] = _make_scene(self.rng)
        self.reset()

    def reset(self, seed: Optional[int] = None) -> None:
        if seed is not None:
            self.rng = random.Random(seed)
            self.scene_seed = seed
            self.walls = _make_scene(self.rng)
        self.x = 0.0
        self.y = 0.0
        self.h = 0.0                     # 航向：从 +Y 顺时针，弧度
        self.time_ms = 0
        self.map_dist: List[float] = [-1.0] * 181
        self.scan_idx = 0
        self.scan_acc = 0
        self.map_last_real_ms = -1
        self.map_real_serial = 0
        self.collided = False
        self.last_cmd: Optional[str] = None
        self.last_cmd_at_ms = -10 ** 9
        self.steps = 0

    # ---------- 几何 ----------
    def forward(self) -> Point:
        return math.sin(self.h), math.cos(self.h)

    def right(self) -> Point:
        return math.cos(self.h), -math.sin(self.h)

    def _raycast_world(self, dx: float, dy: float) -> float:
        best = float('inf')
        x0, y0 = self.x, self.y
        for (ax, ay, bx, by) in self.walls:
            ex, ey = bx - ax, by - ay
            denom = dx * ey - dy * ex
            if abs(denom) < 1e-9:
                continue
            t = ((ax - x0) * ey - (ay - y0) * ex) / denom
            u = ((ax - x0) * dy - (ay - y0) * dx) / denom
            if t > 1e-6 and -1e-6 <= u <= 1 + 1e-6:
                if t < best:
                    best = t
        return best

    def raycast_deg(self, deg: float) -> float:
        """App 极角：0°=左、90°=前、180°=右；返回 cm，>300 无回波返回 -1。"""
        th = math.radians(deg)
        xb = -math.cos(th)      # 车体右向分量
        yb = math.sin(th)       # 车体前向分量
        rx, ry = self.right()
        fx, fy = self.forward()
        dx = xb * rx + yb * fx
        dy = xb * ry + yb * fy
        d = self._raycast_world(dx, dy)
        if d == float('inf') or d > MAP_MAX_CM:
            return -1.0
        if self.cfg.noise_cm > 0:
            d = max(1.0, d + self.rng.gauss(0.0, self.cfg.noise_cm))
        return float(d)

    def _collides(self) -> bool:
        r = self.cfg.robot_r_cm
        x0, y0 = self.x, self.y
        for (ax, ay, bx, by) in self.walls:
            ex, ey = bx - ax, by - ay
            l2 = ex * ex + ey * ey
            if l2 < 1e-9:
                continue
            t = ((x0 - ax) * ex + (y0 - ay) * ey) / l2
            t = 0.0 if t < 0 else (1.0 if t > 1 else t)
            px, py = ax + t * ex, ay + t * ey
            if (x0 - px) ** 2 + (y0 - py) ** 2 < (r - 0.01) ** 2:
                return True
        return False

    # ---------- 动力学 ----------
    def apply_motion(self, cmd: str, dt_ms: int = TICK_MS) -> None:
        dt = dt_ms / 1000.0
        if cmd == '0':
            fx, fy = self.forward()
            self.x += fx * self.cfg.v_cm_s * dt
            self.y += fy * self.cfg.v_cm_s * dt
        elif cmd == '2':
            self.h -= math.radians(self.cfg.omega_deg_s) * dt
        elif cmd == '3':
            self.h += math.radians(self.cfg.omega_deg_s) * dt
        # '4' 或 None：不动
        if self._collides():
            self.collided = True

    # ---------- 传感器（增量扫描） ----------
    def tick_scan(self) -> Optional[float]:
        """每个 tick 调用；到时间就更新一个方向并返回更新的角度（否则 None）。"""
        self.scan_acc += 1
        if self.scan_acc >= SCAN_STEP_TICKS:
            self.scan_acc = 0
            deg = SCAN_DEGS[self.scan_idx]
            self.scan_idx = (self.scan_idx + 1) % len(SCAN_DEGS)
            d = self.raycast_deg(float(deg))
            self.map_dist[deg] = d
            return float(deg)
        return None

    def advance(self, dt_ms: int = TICK_MS) -> None:
        self.time_ms += dt_ms
        self.steps += 1
