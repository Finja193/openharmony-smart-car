"""Generate the app icon: 3D heat-map terrain + car position marker.

Output 1024x1024 + 512x512 PNGs.
"""
import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

S = 1024


def heat(t):
    t = max(0.0, min(1.0, t))
    stops = [
        (0.00, (0, 0, 255)),
        (0.25, (0, 255, 255)),
        (0.50, (0, 255, 0)),
        (0.75, (255, 255, 0)),
        (1.00, (255, 0, 0)),
    ]
    for i in range(1, len(stops)):
        if t <= stops[i][0]:
            a = stops[i - 1]
            b = stops[i]
            k = (t - a[0]) / (b[0] - a[0])
            return tuple(int(round(a[1][j] + (b[1][j] - a[1][j]) * k)) for j in range(3))
    return (255, 0, 0)


# ---------- background ----------
yy = np.linspace(0.0, 1.0, S)[:, None]
top = np.array([14, 30, 52], dtype=np.float64)
bot = np.array([4, 7, 13], dtype=np.float64)
bg = top[None, None, :] * (1 - yy[..., None]) + bot[None, None, :] * yy[..., None]
bg = np.repeat(bg, S, axis=1)

Xg, Yg = np.meshgrid(np.linspace(-1, 1, S), np.linspace(-1, 1, S))
r = np.sqrt((Xg * 0.95) ** 2 + ((Yg + 0.12) * 0.82) ** 2)
glow = np.clip(1 - r, 0, 1) ** 2
bg += glow[..., None] * np.array([10, 44, 78], dtype=np.float64)
bg = np.clip(bg, 0, 255).astype(np.uint8)

canvas = Image.fromarray(bg, 'RGB').convert('RGBA')

# ---------- terrain ----------
N = 30
HEAT_MIN_X, HEAT_MAX_X = -1.0, 1.0


def terrain(X, Z):
    return (0.55
            + 0.27 * math.sin(X * 1.8 + 0.6) * math.cos(Z * 1.5 - 0.4)
            + 0.16 * math.sin((X + Z) * 2.1 + 0.3)
            + 0.10 * math.cos(X * 1.2 - Z * 1.6))


xs = [HEAT_MIN_X + (HEAT_MAX_X - HEAT_MIN_X) * i / (N - 1) for i in range(N)]
zs = [HEAT_MIN_X + (HEAT_MAX_X - HEAT_MIN_X) * j / (N - 1) for j in range(N)]
H = [[terrain(xs[i], zs[j]) for j in range(N)] for i in range(N)]
hmin = min(min(row) for row in H)
hmax = max(max(row) for row in H)
span = max(hmax - hmin, 1e-9)


def proj(X, Z, h):
    sx = 512 + (X - Z) * 190
    sy = 600 + (X + Z) * 95 - (h - hmin) / span * 335
    return (sx, sy)


# normals / light
lx, ly, lz = -0.4, 0.8, -0.45
quads = []
for i in range(N - 1):
    for j in range(N - 1):
        h00 = H[i][j]
        h10 = H[i + 1][j]
        h11 = H[i + 1][j + 1]
        h01 = H[i][j + 1]
        X0, X1 = xs[i], xs[i + 1]
        Z0, Z1 = zs[j], zs[j + 1]
        dx = X1 - X0
        dz = Z1 - Z0
        dyx = h10 - h00
        dyz = h01 - h00
        nx = dyx * dz
        ny = -dx * dz
        nz = dx * dyz
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        diff = 0.6
        if ln > 1e-9:
            nx /= ln; ny /= ln; nz /= ln
            diff = max(0.0, nx * lx + ny * ly + nz * lz)
        bright = 0.55 + 0.45 * diff
        p00 = proj(X0, Z0, h00)
        p10 = proj(X1, Z0, h10)
        p11 = proj(X1, Z1, h11)
        p01 = proj(X0, Z1, h01)
        avg = (h00 + h10 + h11 + h01) / 4
        t = (avg - hmin) / span
        c = heat(t)
        c = tuple(int(max(0, min(255, round(v * bright)))) for v in c)
        quads.append((X0 + Z0, [p00, p10, p11, p01], c))

quads.sort(key=lambda q: q[0])
overlay = Image.new('RGBA', (S, S), (0, 0, 0, 0))
d = ImageDraw.Draw(overlay)
for _, pts, c in quads:
    d.polygon(pts, fill=(c[0], c[1], c[2], 255))
    d.line(pts + [pts[0]], fill=(255, 255, 255, 26), width=1)

# soft shadow under the terrain
sh = Image.new('RGBA', (S, S), (0, 0, 0, 0))
ds = ImageDraw.Draw(sh)
ds.ellipse([170, 640, 870, 900], fill=(0, 0, 0, 130))
sh = sh.filter(ImageFilter.GaussianBlur(40))
canvas = Image.alpha_composite(canvas, sh)
canvas = Image.alpha_composite(canvas, overlay)

# ---------- position pin ----------
pi, pj = 18, 9
ph = H[pi][pj]
px, py = proj(xs[pi], zs[pj], ph)
gx, gy = proj(xs[pi], zs[pj], hmin)

pin_glow = Image.new('RGBA', (S, S), (0, 0, 0, 0))
dg = ImageDraw.Draw(pin_glow)
dg.line([(px, gy), (px, py)], fill=(255, 77, 79, 200), width=18)
dg.ellipse([px - 46, py - 46, px + 46, py + 46], fill=(255, 77, 79, 200))
pin_glow = pin_glow.filter(ImageFilter.GaussianBlur(18))
canvas = Image.alpha_composite(canvas, pin_glow)

d2 = ImageDraw.Draw(canvas)
d2.line([(px, gy), (px, py)], fill=(255, 90, 90, 255), width=13)
d2.ellipse([px - 30, py - 30, px + 30, py + 30], fill=(255, 255, 255, 255))
d2.ellipse([px - 19, py - 19, px + 19, py + 19], fill=(255, 77, 79, 255))

# ---------- cyan data arc (subtle) ----------
arc = Image.new('RGBA', (S, S), (0, 0, 0, 0))
da = ImageDraw.Draw(arc)
da.arc([100, 120, 924, 900], 200, 330, fill=(70, 200, 255, 170), width=12)
da.arc([150, 160, 874, 860], 205, 320, fill=(70, 200, 255, 90), width=6)
arc = arc.filter(ImageFilter.GaussianBlur(3))
canvas = Image.alpha_composite(canvas, arc)

# ---------- rounded mask ----------
mask = Image.new('L', (S, S), 0)
dm = ImageDraw.Draw(mask)
dm.rounded_rectangle([0, 0, S - 1, S - 1], radius=200, fill=255)
canvas.putalpha(mask)

# ---------- save ----------
design_dir = Path(__file__).resolve().parent.parent / 'design'
canvas.save(str(design_dir / 'icon_1024.png'))
small = canvas.resize((512, 512), Image.LANCZOS)
small.save(str(design_dir / 'icon_512.png'))
print('icon saved')
