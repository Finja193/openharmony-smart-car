// libentry.so —— C++ 端侧渲染引擎（NAPI）
//
// 导出：
//   renderField(vals, has, w, h, yaw, pitch) -> ArrayBuffer(RGBA)
//
// 在 C++ 里完成：IDW 插值 → 平滑 → 透视投影 → 法线光照 → 深度排序 → 光栅化 → 等值线
// 输出 RGBA 像素，ArkTS 只需 putImageData 显示。

#include "napi/native_api.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {

const int GRID = 5;
const int DENSE = 26;
const double PI = 3.14159265358979323846;

struct Sample {
    int r;
    int c;
    double v;
};

struct Proj {
    double x;
    double y;
    double depth;
};

struct Cam {
    double yaw;
    double pitch;
    double dist;
    double focal;
    double cx;
    double cy;
    double focusY;

    Proj project(double x, double y, double z) const
    {
        const double cyaw = std::cos(yaw);
        const double syaw = std::sin(yaw);
        const double cp = std::cos(pitch);
        const double sp = std::sin(pitch);
        const double x1 = x * cyaw - z * syaw;
        const double z1 = x * syaw + z * cyaw;
        const double yy = y - focusY;
        const double y2 = yy * cp - z1 * sp;
        const double z2 = yy * sp + z1 * cp;
        const double depth = dist - z2;
        Proj p;
        p.depth = depth;
        if (depth > 0.15) {
            p.x = cx + focal * x1 / depth;
            p.y = cy - focal * y2 / depth;
        } else {
            p.x = cx;
            p.y = cy;
        }
        return p;
    }
};

struct Quad {
    double depth;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    double xs[4];
    double ys[4];
};

inline double clamp01(double x)
{
    return x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x);
}

void heatRgb(double t, double& r, double& g, double& b)
{
    t = clamp01(t);
    static const double stops[5][4] = {
        {0.00, 0, 0, 255},
        {0.25, 0, 255, 255},
        {0.50, 0, 255, 0},
        {0.75, 255, 255, 0},
        {1.00, 255, 0, 0},
    };
    for (int i = 1; i < 5; ++i) {
        if (t <= stops[i][0]) {
            const double k = (t - stops[i - 1][0]) / (stops[i][0] - stops[i - 1][0]);
            r = stops[i - 1][1] + (stops[i][1] - stops[i - 1][1]) * k;
            g = stops[i - 1][2] + (stops[i][2] - stops[i - 1][2]) * k;
            b = stops[i - 1][3] + (stops[i][3] - stops[i - 1][3]) * k;
            return;
        }
    }
    r = 255.0;
    g = 0.0;
    b = 0.0;
}

inline void putPx(uint8_t* img, int w, int h, int x, int y, uint8_t r, uint8_t g, uint8_t b)
{
    if (x < 0 || y < 0 || x >= w || y >= h) {
        return;
    }
    uint8_t* p = img + (static_cast<size_t>(y) * w + x) * 4;
    p[0] = b;
    p[1] = g;
    p[2] = r;
    p[3] = 255;
}

inline void blendPx(uint8_t* img, int w, int h, int x, int y, double r, double g, double b, double a)
{
    if (x < 0 || y < 0 || x >= w || y >= h) {
        return;
    }
    int a8 = static_cast<int>(a * 255.0 + 0.5);
    if (a8 <= 0) {
        return;
    }
    if (a8 > 255) {
        a8 = 255;
    }
    const int inv = 255 - a8;
    uint8_t* p = img + (static_cast<size_t>(y) * w + x) * 4;
    const int rr = static_cast<int>(r);
    const int gg = static_cast<int>(g);
    const int bb = static_cast<int>(b);
    p[0] = static_cast<uint8_t>((p[0] * inv + bb * a8) / 255);
    p[1] = static_cast<uint8_t>((p[1] * inv + gg * a8) / 255);
    p[2] = static_cast<uint8_t>((p[2] * inv + rr * a8) / 255);
    p[3] = 255;
}

void fillQuad(uint8_t* img, int w, int h, const Quad& q)
{
    double minY = q.ys[0];
    double maxY = q.ys[0];
    for (int k = 1; k < 4; ++k) {
        if (q.ys[k] < minY) {
            minY = q.ys[k];
        }
        if (q.ys[k] > maxY) {
            maxY = q.ys[k];
        }
    }
    int y0 = static_cast<int>(std::floor(minY));
    int y1 = static_cast<int>(std::ceil(maxY));
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 >= h) {
        y1 = h - 1;
    }
    for (int y = y0; y <= y1; ++y) {
        double xl = 1e18;
        double xr = -1e18;
        for (int k = 0; k < 4; ++k) {
            const int a = k;
            const int b = (k + 1) % 4;
            const double ya = q.ys[a];
            const double yb = q.ys[b];
            if ((ya <= y && yb > y) || (yb <= y && ya > y)) {
                const double x = q.xs[a] + (y - ya) * (q.xs[b] - q.xs[a]) / (yb - ya);
                if (x < xl) {
                    xl = x;
                }
                if (x > xr) {
                    xr = x;
                }
            }
        }
        if (xl > xr) {
            continue;
        }
        int xi0 = static_cast<int>(std::ceil(xl));
        int xi1 = static_cast<int>(std::floor(xr));
        if (xi0 < 0) {
            xi0 = 0;
        }
        if (xi1 >= w) {
            xi1 = w - 1;
        }
        for (int x = xi0; x <= xi1; ++x) {
            putPx(img, w, h, x, y, q.r, q.g, q.b);
        }
    }
}

void drawLine(uint8_t* img, int w, int h, double x0, double y0, double x1, double y1,
              double cr, double cg, double cb, double alpha)
{
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    int steps = static_cast<int>(std::ceil(std::max(std::fabs(dx), std::fabs(dy))));
    if (steps <= 0) {
        return;
    }
    for (int s = 0; s <= steps; ++s) {
        const double t = static_cast<double>(s) / steps;
        const int x = static_cast<int>(std::lround(x0 + dx * t));
        const int y = static_cast<int>(std::lround(y0 + dy * t));
        blendPx(img, w, h, x, y, cr, cg, cb, alpha);
    }
}

void renderField(const double* vals, const bool* has, int w, int h,
                 double yaw, double pitch, uint8_t* img)
{
    // 背景 #161b22
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
        img[i * 4 + 0] = 34;
        img[i * 4 + 1] = 27;
        img[i * 4 + 2] = 22;
        img[i * 4 + 3] = 255;
    }

    // 有效点
    std::vector<Sample> pts;
    pts.reserve(GRID * GRID);
    bool first = true;
    double vmin = 0.0;
    double vmax = 0.0;
    for (int r = 0; r < GRID; ++r) {
        for (int c = 0; c < GRID; ++c) {
            const int idx = r * GRID + c;
            if (!has[idx]) {
                continue;
            }
            Sample s;
            s.r = r;
            s.c = c;
            s.v = vals[idx];
            pts.push_back(s);
            if (first) {
                vmin = s.v;
                vmax = s.v;
                first = false;
            } else {
                if (s.v < vmin) {
                    vmin = s.v;
                }
                if (s.v > vmax) {
                    vmax = s.v;
                }
            }
        }
    }
    if (pts.empty()) {
        return;
    }
    const double span = (vmax - vmin) > 1e-9 ? (vmax - vmin) : 1.0;

    // IDW 插值（p=2）
    const int n = DENSE;
    std::vector<double> field(static_cast<size_t>(n) * n, 0.0);
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double x = (GRID - 1) * static_cast<double>(i) / (n - 1);
            const double y = (GRID - 1) * static_cast<double>(j) / (n - 1);
            double num = 0.0;
            double den = 0.0;
            for (const Sample& p : pts) {
                const double dx = p.c - x;
                const double dy = p.r - y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < 1e-9) {
                    num = p.v;
                    den = 1.0;
                    break;
                }
                const double wgt = 1.0 / d2;
                num += wgt * p.v;
                den += wgt;
            }
            field[static_cast<size_t>(j) * n + i] = den > 0.0 ? num / den : vmin;
        }
    }
    // 平滑 2 遍
    std::vector<double> tmp(field);
    for (int pass = 0; pass < 2; ++pass) {
        tmp = field;
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                double sum = 0.0;
                int cnt = 0;
                for (int dj = -1; dj <= 1; ++dj) {
                    for (int di = -1; di <= 1; ++di) {
                        const int ii = i + di;
                        const int jj = j + dj;
                        if (ii < 0 || ii >= n || jj < 0 || jj >= n) {
                            continue;
                        }
                        sum += tmp[static_cast<size_t>(jj) * n + ii];
                        ++cnt;
                    }
                }
                field[static_cast<size_t>(j) * n + i] = sum / cnt;
            }
        }
    }

    // 相机
    Cam cam;
    cam.yaw = yaw;
    cam.pitch = pitch;
    cam.dist = 6.6;
    cam.focal = (h * 0.5) / std::tan(20.0 * PI / 180.0);
    cam.cx = w * 0.5;
    cam.cy = h * 0.52;
    cam.focusY = 0.55;

    const double yScale = 1.4 / span;

    // 地面网格
    for (int gi = 0; gi < GRID; ++gi) {
        const double gx = gi - (GRID - 1) / 2.0;
        Proj a = cam.project(gx, 0.0, -(GRID - 1) / 2.0);
        Proj b = cam.project(gx, 0.0, (GRID - 1) / 2.0);
        drawLine(img, w, h, a.x, a.y, b.x, b.y, 160, 180, 210, 0.22);
        a = cam.project(-(GRID - 1) / 2.0, 0.0, gx);
        b = cam.project((GRID - 1) / 2.0, 0.0, gx);
        drawLine(img, w, h, a.x, a.y, b.x, b.y, 160, 180, 210, 0.22);
    }

    // 生成面片
    std::vector<Quad> quads;
    quads.reserve(static_cast<size_t>(n - 1) * (n - 1));
    for (int j = 0; j < n - 1; ++j) {
        for (int i = 0; i < n - 1; ++i) {
            const double v00 = field[static_cast<size_t>(j) * n + i];
            const double v10 = field[static_cast<size_t>(j) * n + i + 1];
            const double v11 = field[static_cast<size_t>(j + 1) * n + i + 1];
            const double v01 = field[static_cast<size_t>(j + 1) * n + i];
            const double avg = (v00 + v10 + v11 + v01) / 4.0;
            const double gx0 = (GRID - 1) * static_cast<double>(i) / (n - 1);
            const double gx1 = (GRID - 1) * static_cast<double>(i + 1) / (n - 1);
            const double gz0 = (GRID - 1) * static_cast<double>(j) / (n - 1);
            const double gz1 = (GRID - 1) * static_cast<double>(j + 1) / (n - 1);
            const double ox = (GRID - 1) / 2.0;
            Proj p00 = cam.project(gx0 - ox, (v00 - vmin) * yScale, gz0 - ox);
            Proj p10 = cam.project(gx1 - ox, (v10 - vmin) * yScale, gz0 - ox);
            Proj p11 = cam.project(gx1 - ox, (v11 - vmin) * yScale, gz1 - ox);
            Proj p01 = cam.project(gx0 - ox, (v01 - vmin) * yScale, gz1 - ox);
            Quad q;
            q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4.0;
            // 光照
            const double dxg = 1.0;
            const double dzg = 1.0;
            const double dyx = (v10 - v00) * yScale;
            const double dyz = (v01 - v00) * yScale;
            double nx = dyx * dzg;
            double ny = -dxg * dzg;
            double nz = dxg * dyz;
            const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
            double diffuse = 0.6;
            if (len > 1e-9) {
                nx /= len;
                ny /= len;
                nz /= len;
                diffuse = nx * (-0.4) + ny * 0.8 + nz * (-0.45);
                if (diffuse < 0.0) {
                    diffuse = 0.0;
                }
            }
            double bright = 0.55 + 0.45 * diffuse;
            double fogT = clamp01((q.depth - 5.0) / 5.0);
            bright *= (1.0 - 0.15 * fogT);
            double cr = 0;
            double cg = 0;
            double cb = 0;
            heatRgb((avg - vmin) / span, cr, cg, cb);
            q.r = static_cast<uint8_t>(std::lround(std::min(255.0, cr * bright)));
            q.g = static_cast<uint8_t>(std::lround(std::min(255.0, cg * bright)));
            q.b = static_cast<uint8_t>(std::lround(std::min(255.0, cb * bright)));

            // 屏幕坐标，稍微外扩 1.5% 补缝
            double xs[4] = {p00.x, p10.x, p11.x, p01.x};
            double ys[4] = {p00.y, p10.y, p11.y, p01.y};
            const double mx = (xs[0] + xs[1] + xs[2] + xs[3]) / 4.0;
            const double my = (ys[0] + ys[1] + ys[2] + ys[3]) / 4.0;
            for (int k = 0; k < 4; ++k) {
                q.xs[k] = mx + (xs[k] - mx) * 1.015;
                q.ys[k] = my + (ys[k] - my) * 1.015;
            }
            quads.push_back(q);
        }
    }
    std::sort(quads.begin(), quads.end(), [](const Quad& a, const Quad& b) {
        return a.depth > b.depth;
    });
    for (const Quad& q : quads) {
        fillQuad(img, w, h, q);
    }

    // 等值线（Marching Squares，4 层）
    const int lines = 4;
    for (int li = 1; li <= lines; ++li) {
        const double level = vmin + span * li / (lines + 1);
        for (int j = 0; j < n - 1; ++j) {
            for (int i = 0; i < n - 1; ++i) {
                const double a = field[static_cast<size_t>(j) * n + i];
                const double b = field[static_cast<size_t>(j) * n + i + 1];
                const double c2 = field[static_cast<size_t>(j + 1) * n + i + 1];
                const double d = field[static_cast<size_t>(j + 1) * n + i];
                const int idx = (a > level ? 1 : 0) | (b > level ? 2 : 0)
                    | (c2 > level ? 4 : 0) | (d > level ? 8 : 0);
                if (idx == 0 || idx == 15) {
                    continue;
                }
                const double gx0 = (GRID - 1) * static_cast<double>(i) / (n - 1);
                const double gx1 = (GRID - 1) * static_cast<double>(i + 1) / (n - 1);
                const double gz0 = (GRID - 1) * static_cast<double>(j) / (n - 1);
                const double gz1 = (GRID - 1) * static_cast<double>(j + 1) / (n - 1);
                double px[4] = {0, 0, 0, 0};
                double pz[4] = {0, 0, 0, 0};
                int pc = 0;
                if ((a > level) != (b > level)) {
                    const double t = (level - a) / ((b - a) != 0.0 ? (b - a) : 1e-9);
                    px[pc] = gx0 + (gx1 - gx0) * t;
                    pz[pc] = gz0;
                    ++pc;
                }
                if ((b > level) != (c2 > level)) {
                    const double t = (level - b) / ((c2 - b) != 0.0 ? (c2 - b) : 1e-9);
                    px[pc] = gx1;
                    pz[pc] = gz0 + (gz1 - gz0) * t;
                    ++pc;
                }
                if ((c2 > level) != (d > level)) {
                    const double t = (level - c2) / ((d - c2) != 0.0 ? (d - c2) : 1e-9);
                    px[pc] = gx1 + (gx0 - gx1) * t;
                    pz[pc] = gz1;
                    ++pc;
                }
                if ((d > level) != (a > level)) {
                    const double t = (level - d) / ((a - d) != 0.0 ? (a - d) : 1e-9);
                    px[pc] = gx0;
                    pz[pc] = gz1 + (gz0 - gz1) * t;
                    ++pc;
                }
                if (pc >= 2) {
                    const double ox = (GRID - 1) / 2.0;
                    const double yy = (level - vmin) * yScale;
                    Proj s = cam.project(px[0] - ox, yy, pz[0] - ox);
                    Proj e = cam.project(px[1] - ox, yy, pz[1] - ox);
                    drawLine(img, w, h, s.x, s.y, e.x, e.y, 255, 255, 255, 0.5);
                }
            }
        }
    }
}

bool buildDense(const double* vals, const bool* has, int rows, int cols, int n,
                std::vector<double>& field, double& vmin, double& vmax)
{
    std::vector<Sample> pts;
    bool first = true;
    vmin = 0.0;
    vmax = 0.0;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int idx = r * cols + c;
            if (!has[idx]) {
                continue;
            }
            Sample s;
            s.r = r;
            s.c = c;
            s.v = vals[idx];
            pts.push_back(s);
            if (first) {
                vmin = s.v;
                vmax = s.v;
                first = false;
            } else {
                if (s.v < vmin) {
                    vmin = s.v;
                }
                if (s.v > vmax) {
                    vmax = s.v;
                }
            }
        }
    }
    if (pts.empty()) {
        return false;
    }
    field.assign(static_cast<size_t>(n) * n, 0.0);
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const double x = (cols - 1) * static_cast<double>(i) / (n - 1);
            const double y = (rows - 1) * static_cast<double>(j) / (n - 1);
            double num = 0.0;
            double den = 0.0;
            for (const Sample& p : pts) {
                const double dx = p.c - x;
                const double dy = p.r - y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < 1e-9) {
                    num = p.v;
                    den = 1.0;
                    break;
                }
                const double wgt = 1.0 / d2;
                num += wgt * p.v;
                den += wgt;
            }
            field[static_cast<size_t>(j) * n + i] = den > 0.0 ? num / den : vmin;
        }
    }
    std::vector<double> src;
    for (int pass = 0; pass < 2; ++pass) {
        src = field;
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                double sum = 0.0;
                int cnt = 0;
                for (int dj = -1; dj <= 1; ++dj) {
                    for (int di = -1; di <= 1; ++di) {
                        const int ii = i + di;
                        const int jj = j + dj;
                        if (ii < 0 || ii >= n || jj < 0 || jj >= n) {
                            continue;
                        }
                        sum += src[static_cast<size_t>(jj) * n + ii];
                        ++cnt;
                    }
                }
                field[static_cast<size_t>(j) * n + i] = sum / cnt;
            }
        }
    }
    return true;
}

void fillRectBgr(uint8_t* img, int w, int h, int x, int y, int rw, int rh,
                 uint8_t r, uint8_t g, uint8_t b)
{
    const int x1 = std::max(0, x);
    const int y1 = std::max(0, y);
    const int x2 = std::min(w, x + rw);
    const int y2 = std::min(h, y + rh);
    for (int yy = y1; yy < y2; ++yy) {
        for (int xx = x1; xx < x2; ++xx) {
            putPx(img, w, h, xx, yy, r, g, b);
        }
    }
}

void fillQuadAlpha(uint8_t* img, int w, int h, const Quad& q, double alpha)
{
    double minY = q.ys[0];
    double maxY = q.ys[0];
    for (int k = 1; k < 4; ++k) {
        if (q.ys[k] < minY) {
            minY = q.ys[k];
        }
        if (q.ys[k] > maxY) {
            maxY = q.ys[k];
        }
    }
    int y0 = static_cast<int>(std::floor(minY));
    int y1 = static_cast<int>(std::ceil(maxY));
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 >= h) {
        y1 = h - 1;
    }
    for (int y = y0; y <= y1; ++y) {
        double xl = 1e18;
        double xr = -1e18;
        for (int k = 0; k < 4; ++k) {
            const int a = k;
            const int b = (k + 1) % 4;
            const double ya = q.ys[a];
            const double yb = q.ys[b];
            if ((ya <= y && yb > y) || (yb <= y && ya > y)) {
                const double x = q.xs[a] + (y - ya) * (q.xs[b] - q.xs[a]) / (yb - ya);
                if (x < xl) {
                    xl = x;
                }
                if (x > xr) {
                    xr = x;
                }
            }
        }
        if (xl > xr) {
            continue;
        }
        int xi0 = static_cast<int>(std::ceil(xl));
        int xi1 = static_cast<int>(std::floor(xr));
        if (xi0 < 0) {
            xi0 = 0;
        }
        if (xi1 >= w) {
            xi1 = w - 1;
        }
        for (int x = xi0; x <= xi1; ++x) {
            blendPx(img, w, h, x, y, q.r, q.g, q.b, alpha);
        }
    }
}

void renderVolume(const double* topVals, const bool* topHas,
                  const double* botVals, const bool* botHas,
                  int w, int h, double yaw, double pitch, uint8_t* img)
{
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
        img[i * 4 + 0] = 34;
        img[i * 4 + 1] = 27;
        img[i * 4 + 2] = 22;
        img[i * 4 + 3] = 255;
    }
    const int n = 10;
    const int nz = 5;
    std::vector<double> top;
    std::vector<double> bot;
    double tmin = 0;
    double tmax = 0;
    double bmin = 0;
    double bmax = 0;
    bool anyTop = buildDense(topVals, topHas, GRID, GRID, n, top, tmin, tmax);
    bool anyBot = buildDense(botVals, botHas, GRID, GRID, n, bot, bmin, bmax);
    if (!anyTop && !anyBot) {
        return;
    }
    if (!anyTop) {
        top = bot;
        tmin = bmin;
        tmax = bmax;
    }
    if (!anyBot) {
        bot = top;
        bmin = tmin;
        bmax = tmax;
    }
    const double vmin = std::min(tmin, bmin);
    const double vmax = std::max(tmax, bmax);
    const double span = (vmax - vmin) > 1e-9 ? (vmax - vmin) : 1.0;
    const double height = 2.0;

    Cam cam;
    cam.yaw = yaw;
    cam.pitch = pitch;
    cam.dist = 7.8;
    cam.focal = (h * 0.5) / std::tan(20.0 * PI / 180.0);
    cam.cx = w * 0.5;
    cam.cy = h * 0.50;
    cam.focusY = height * 0.5;

    // 线框
    const double bx[2] = {-2.0, 2.0};
    const double bz[2] = {-2.0, 2.0};
    const double by[2] = {0.0, height};
    struct P3 {
        double x;
        double y;
        double z;
    };
    for (int iy = 0; iy < 2; ++iy) {
        for (int iz = 0; iz < 2; ++iz) {
            P3 a = {bx[0], by[iy], bz[iz]};
            P3 b = {bx[1], by[iy], bz[iz]};
            Proj pa = cam.project(a.x, a.y, a.z);
            Proj pb = cam.project(b.x, b.y, b.z);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.5);
        }
        for (int ix = 0; ix < 2; ++ix) {
            P3 a = {bx[ix], by[iy], bz[0]};
            P3 b = {bx[ix], by[iy], bz[1]};
            Proj pa = cam.project(a.x, a.y, a.z);
            Proj pb = cam.project(b.x, b.y, b.z);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.5);
        }
    }
    for (int ix = 0; ix < 2; ++ix) {
        for (int iz = 0; iz < 2; ++iz) {
            P3 a = {bx[ix], by[0], bz[iz]};
            P3 b = {bx[ix], by[1], bz[iz]};
            Proj pa = cam.project(a.x, a.y, a.z);
            Proj pb = cam.project(b.x, b.y, b.z);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.5);
        }
    }

    // 切片
    std::vector<Quad> quads;
    quads.reserve(static_cast<size_t>(nz) * (n - 1) * (n - 1));
    const double ox = (GRID - 1) / 2.0;
    for (int k = 0; k < nz; ++k) {
        const double t = static_cast<double>(k) / (nz - 1);
        const double yw = t * height;
        for (int j = 0; j < n - 1; ++j) {
            for (int i = 0; i < n - 1; ++i) {
                const size_t p = static_cast<size_t>(j) * n + i;
                const double v00 = bot[p] * (1.0 - t) + top[p] * t;
                const double v10 = bot[p + 1] * (1.0 - t) + top[p + 1] * t;
                const double v11 = bot[p + n + 1] * (1.0 - t) + top[p + n + 1] * t;
                const double v01 = bot[p + n] * (1.0 - t) + top[p + n] * t;
                const double avg = (v00 + v10 + v11 + v01) / 4.0;
                const double gx0 = (GRID - 1) * static_cast<double>(i) / (n - 1) - ox;
                const double gx1 = (GRID - 1) * static_cast<double>(i + 1) / (n - 1) - ox;
                const double gz0 = (GRID - 1) * static_cast<double>(j) / (n - 1) - ox;
                const double gz1 = (GRID - 1) * static_cast<double>(j + 1) / (n - 1) - ox;
                Proj p00 = cam.project(gx0, yw, gz0);
                Proj p10 = cam.project(gx1, yw, gz0);
                Proj p11 = cam.project(gx1, yw, gz1);
                Proj p01 = cam.project(gx0, yw, gz1);
                Quad q;
                q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4.0;
                double cr = 0;
                double cg = 0;
                double cb = 0;
                heatRgb((avg - vmin) / span, cr, cg, cb);
                q.r = static_cast<uint8_t>(std::lround(cr));
                q.g = static_cast<uint8_t>(std::lround(cg));
                q.b = static_cast<uint8_t>(std::lround(cb));
                q.xs[0] = p00.x; q.ys[0] = p00.y;
                q.xs[1] = p10.x; q.ys[1] = p10.y;
                q.xs[2] = p11.x; q.ys[2] = p11.y;
                q.xs[3] = p01.x; q.ys[3] = p01.y;
                quads.push_back(q);
            }
        }
    }
    std::sort(quads.begin(), quads.end(), [](const Quad& a, const Quad& b) {
        return a.depth > b.depth;
    });
    for (const Quad& q : quads) {
        fillQuadAlpha(img, w, h, q, 0.45);
    }
    // 再叠一遍线框（切片半透明，框线放上层更清楚）
    for (int iy = 0; iy < 2; ++iy) {
        for (int iz = 0; iz < 2; ++iz) {
            Proj pa = cam.project(bx[0], by[iy], bz[iz]);
            Proj pb = cam.project(bx[1], by[iy], bz[iz]);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.35);
        }
        for (int ix = 0; ix < 2; ++ix) {
            Proj pa = cam.project(bx[ix], by[iy], bz[0]);
            Proj pb = cam.project(bx[ix], by[iy], bz[1]);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.35);
        }
    }
    for (int ix = 0; ix < 2; ++ix) {
        for (int iz = 0; iz < 2; ++iz) {
            Proj pa = cam.project(bx[ix], by[0], bz[iz]);
            Proj pb = cam.project(bx[ix], by[1], bz[iz]);
            drawLine(img, w, h, pa.x, pa.y, pb.x, pb.y, 160, 180, 210, 0.35);
        }
    }
    // 每层切片的边界，明确"叠了几层"
    for (int k = 0; k < nz; ++k) {
        const double yw = static_cast<double>(k) / (nz - 1) * height;
        Proj c0 = cam.project(-2.0, yw, -2.0);
        Proj c1 = cam.project(2.0, yw, -2.0);
        Proj c2 = cam.project(2.0, yw, 2.0);
        Proj c3 = cam.project(-2.0, yw, 2.0);
        drawLine(img, w, h, c0.x, c0.y, c1.x, c1.y, 255, 255, 255, 0.30);
        drawLine(img, w, h, c1.x, c1.y, c2.x, c2.y, 255, 255, 255, 0.30);
        drawLine(img, w, h, c2.x, c2.y, c3.x, c3.y, 255, 255, 255, 0.30);
        drawLine(img, w, h, c3.x, c3.y, c0.x, c0.y, 255, 255, 255, 0.30);
    }
}

void renderMulti(const double* allVals, const bool* allHas, int w, int h,
                 double yaw, double pitch, int selected, uint8_t* img)
{
    for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
        img[i * 4 + 0] = 34;
        img[i * 4 + 1] = 27;
        img[i * 4 + 2] = 22;
        img[i * 4 + 3] = 255;
    }
    const int n = 12;
    const int cols = 4;
    const int rows = 2;
    const double pad = 8.0;
    const double cw = (w - pad * (cols + 1)) / cols;
    const double ch = (h - pad * (rows + 1)) / rows;
    for (int f = 0; f < 8; ++f) {
        const int col = f % cols;
        const int row = f / cols;
        const int x0 = static_cast<int>(pad + col * (cw + pad));
        const int y0 = static_cast<int>(pad + row * (ch + pad));
        fillRectBgr(img, w, h, x0, y0, static_cast<int>(cw), static_cast<int>(ch), 14, 17, 22);
        if (f == selected) {
            fillRectBgr(img, w, h, x0, y0, static_cast<int>(cw), 2, 47, 109, 246);
            fillRectBgr(img, w, h, x0, y0 + static_cast<int>(ch) - 2, static_cast<int>(cw), 2, 47, 109, 246);
            fillRectBgr(img, w, h, x0, y0, 2, static_cast<int>(ch), 47, 109, 246);
            fillRectBgr(img, w, h, x0 + static_cast<int>(cw) - 2, y0, 2, static_cast<int>(ch), 47, 109, 246);
        } else {
            fillRectBgr(img, w, h, x0, y0, static_cast<int>(cw), 1, 27, 35, 48);
            fillRectBgr(img, w, h, x0, y0 + static_cast<int>(ch) - 1, static_cast<int>(cw), 1, 27, 35, 48);
            fillRectBgr(img, w, h, x0, y0, 1, static_cast<int>(ch), 27, 35, 48);
            fillRectBgr(img, w, h, x0 + static_cast<int>(cw) - 1, y0, 1, static_cast<int>(ch), 27, 35, 48);
        }
        std::vector<double> field;
        double vmin = 0;
        double vmax = 0;
        if (!buildDense(allVals + f * GRID * GRID, allHas + f * GRID * GRID,
                        GRID, GRID, n, field, vmin, vmax)) {
            continue;
        }
        const double span = (vmax - vmin) > 1e-9 ? (vmax - vmin) : 1.0;
        const double yScale = 1.4 / span;
        Cam cam;
        cam.yaw = yaw;
        cam.pitch = pitch;
        cam.dist = 6.8;
        cam.focal = std::min(cw * 0.75, ch * 1.15);
        cam.cx = x0 + cw / 2.0;
        cam.cy = y0 + ch * 0.58;
        cam.focusY = 0.55;
        std::vector<Quad> quads;
        const double ox = (GRID - 1) / 2.0;
        for (int j = 0; j < n - 1; ++j) {
            for (int i = 0; i < n - 1; ++i) {
                const double v00 = field[static_cast<size_t>(j) * n + i];
                const double v10 = field[static_cast<size_t>(j) * n + i + 1];
                const double v11 = field[static_cast<size_t>(j + 1) * n + i + 1];
                const double v01 = field[static_cast<size_t>(j + 1) * n + i];
                const double avg = (v00 + v10 + v11 + v01) / 4.0;
                const double gx0 = (GRID - 1) * static_cast<double>(i) / (n - 1);
                const double gx1 = (GRID - 1) * static_cast<double>(i + 1) / (n - 1);
                const double gz0 = (GRID - 1) * static_cast<double>(j) / (n - 1);
                const double gz1 = (GRID - 1) * static_cast<double>(j + 1) / (n - 1);
                Proj p00 = cam.project(gx0 - ox, (v00 - vmin) * yScale, gz0 - ox);
                Proj p10 = cam.project(gx1 - ox, (v10 - vmin) * yScale, gz0 - ox);
                Proj p11 = cam.project(gx1 - ox, (v11 - vmin) * yScale, gz1 - ox);
                Proj p01 = cam.project(gx0 - ox, (v01 - vmin) * yScale, gz1 - ox);
                Quad q;
                q.depth = (p00.depth + p10.depth + p11.depth + p01.depth) / 4.0;
                const double dyx = (v10 - v00) * yScale;
                const double dyz = (v01 - v00) * yScale;
                double nx = dyx;
                double ny = -1.0;
                double nz = dyz;
                const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
                double diffuse = 0.6;
                if (len > 1e-9) {
                    nx /= len;
                    ny /= len;
                    nz /= len;
                    diffuse = nx * (-0.4) + ny * 0.8 + nz * (-0.45);
                    if (diffuse < 0.0) {
                        diffuse = 0.0;
                    }
                }
                const double bright = 0.55 + 0.45 * diffuse;
                double cr = 0;
                double cg = 0;
                double cb = 0;
                heatRgb((avg - vmin) / span, cr, cg, cb);
                q.r = static_cast<uint8_t>(std::lround(std::min(255.0, cr * bright)));
                q.g = static_cast<uint8_t>(std::lround(std::min(255.0, cg * bright)));
                q.b = static_cast<uint8_t>(std::lround(std::min(255.0, cb * bright)));
                double xs[4] = {p00.x, p10.x, p11.x, p01.x};
                double ys[4] = {p00.y, p10.y, p11.y, p01.y};
                const double mx = (xs[0] + xs[1] + xs[2] + xs[3]) / 4.0;
                const double my = (ys[0] + ys[1] + ys[2] + ys[3]) / 4.0;
                for (int k = 0; k < 4; ++k) {
                    q.xs[k] = mx + (xs[k] - mx) * 1.015;
                    q.ys[k] = my + (ys[k] - my) * 1.015;
                }
                quads.push_back(q);
            }
        }
        std::sort(quads.begin(), quads.end(), [](const Quad& a, const Quad& b) {
            return a.depth > b.depth;
        });
        for (const Quad& q : quads) {
            fillQuad(img, w, h, q);
        }
    }
}

napi_value RenderVolume(napi_env env, napi_callback_info info)
{
    size_t argc = 8;
    napi_value args[8];
    napi_get_cb_info(env, info, &argc, args, nullptr, nullptr);
    if (argc < 8) {
        return nullptr;
    }
    double topVals[GRID * GRID] = {0};
    double botVals[GRID * GRID] = {0};
    bool topHas[GRID * GRID] = {false};
    bool botHas[GRID * GRID] = {false};
    uint32_t len = 0;
    napi_get_array_length(env, args[0], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        napi_get_element(env, args[0], i, &v);
        double d = 0.0;
        napi_get_value_double(env, v, &d);
        topVals[i] = d;
    }
    napi_get_array_length(env, args[1], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        int32_t b = 0;
        napi_get_element(env, args[1], i, &v);
        napi_get_value_int32(env, v, &b);
        topHas[i] = (b != 0);
    }
    napi_get_array_length(env, args[2], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        napi_get_element(env, args[2], i, &v);
        double d = 0.0;
        napi_get_value_double(env, v, &d);
        botVals[i] = d;
    }
    napi_get_array_length(env, args[3], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        int32_t b = 0;
        napi_get_element(env, args[3], i, &v);
        napi_get_value_int32(env, v, &b);
        botHas[i] = (b != 0);
    }
    int32_t w = 0;
    int32_t h = 0;
    double yaw = 0.6;
    double pitch = 0.95;
    napi_get_value_int32(env, args[4], &w);
    napi_get_value_int32(env, args[5], &h);
    napi_get_value_double(env, args[6], &yaw);
    napi_get_value_double(env, args[7], &pitch);
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) {
        return nullptr;
    }
    napi_value ab = nullptr;
    void* data = nullptr;
    const size_t bytes = static_cast<size_t>(w) * h * 4;
    if (napi_create_arraybuffer(env, bytes, &data, &ab) != napi_ok) {
        return nullptr;
    }
    renderVolume(topVals, topHas, botVals, botHas, w, h, yaw, pitch, static_cast<uint8_t*>(data));
    return ab;
}

napi_value RenderMulti(napi_env env, napi_callback_info info)
{
    size_t argc = 7;
    napi_value args[7];
    napi_get_cb_info(env, info, &argc, args, nullptr, nullptr);
    if (argc < 7) {
        return nullptr;
    }
    const int total = 8 * GRID * GRID;
    std::vector<double> vals(static_cast<size_t>(total), 0.0);
    bool has[8 * GRID * GRID] = {false};
    uint32_t len = 0;
    napi_get_array_length(env, args[0], &len);
    for (uint32_t i = 0; i < len && i < static_cast<uint32_t>(total); ++i) {
        napi_value v;
        napi_get_element(env, args[0], i, &v);
        double d = 0.0;
        napi_get_value_double(env, v, &d);
        vals[i] = d;
    }
    napi_get_array_length(env, args[1], &len);
    for (uint32_t i = 0; i < len && i < static_cast<uint32_t>(total); ++i) {
        napi_value v;
        int32_t b = 0;
        napi_get_element(env, args[1], i, &v);
        napi_get_value_int32(env, v, &b);
        has[i] = (b != 0);
    }
    int32_t w = 0;
    int32_t h = 0;
    double yaw = 0.6;
    double pitch = 0.95;
    int32_t selected = 0;
    napi_get_value_int32(env, args[2], &w);
    napi_get_value_int32(env, args[3], &h);
    napi_get_value_double(env, args[4], &yaw);
    napi_get_value_double(env, args[5], &pitch);
    napi_get_value_int32(env, args[6], &selected);
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) {
        return nullptr;
    }
    napi_value ab = nullptr;
    void* data = nullptr;
    const size_t bytes = static_cast<size_t>(w) * h * 4;
    if (napi_create_arraybuffer(env, bytes, &data, &ab) != napi_ok) {
        return nullptr;
    }
    renderMulti(vals.data(), has, w, h, yaw, pitch, selected, static_cast<uint8_t*>(data));
    return ab;
}

napi_value RenderField(napi_env env, napi_callback_info info)
{
    size_t argc = 6;
    napi_value args[6];
    napi_get_cb_info(env, info, &argc, args, nullptr, nullptr);

    double vals[GRID * GRID] = {0};
    bool has[GRID * GRID] = {false};
    if (argc < 6) {
        return nullptr;
    }
    uint32_t len = 0;
    napi_get_array_length(env, args[0], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        napi_get_element(env, args[0], i, &v);
        double d = 0.0;
        napi_get_value_double(env, v, &d);
        vals[i] = d;
    }
    napi_get_array_length(env, args[1], &len);
    for (uint32_t i = 0; i < len && i < GRID * GRID; ++i) {
        napi_value v;
        napi_get_element(env, args[1], i, &v);
        int32_t b = 0;
        napi_get_value_int32(env, v, &b);
        has[i] = (b != 0);
    }
    int32_t w = 0;
    int32_t h = 0;
    double yaw = 0.6;
    double pitch = 0.95;
    napi_get_value_int32(env, args[2], &w);
    napi_get_value_int32(env, args[3], &h);
    napi_get_value_double(env, args[4], &yaw);
    napi_get_value_double(env, args[5], &pitch);
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) {
        return nullptr;
    }

    napi_value ab = nullptr;
    void* data = nullptr;
    const size_t bytes = static_cast<size_t>(w) * h * 4;
    if (napi_create_arraybuffer(env, bytes, &data, &ab) != napi_ok) {
        return nullptr;
    }
    renderField(vals, has, w, h, yaw, pitch, static_cast<uint8_t*>(data));
    return ab;
}

napi_value Init(napi_env env, napi_value exports)
{
    napi_property_descriptor desc[] = {
        {"renderField", nullptr, RenderField, nullptr, nullptr, nullptr, napi_default, nullptr},
        {"renderVolume", nullptr, RenderVolume, nullptr, nullptr, nullptr, napi_default, nullptr},
        {"renderMulti", nullptr, RenderMulti, nullptr, nullptr, nullptr, napi_default, nullptr},
    };
    napi_define_properties(env, exports, sizeof(desc) / sizeof(desc[0]), desc);
    return exports;
}

napi_module entryModule = {
    NAPI_MODULE_VERSION,
    0,
    nullptr,
    Init,
    "entry",
    nullptr,
    {0, 0, 0, 0},
};

} // namespace

extern "C" __attribute__((constructor)) void RegisterEntryModule(void)
{
    napi_module_register(&entryModule);
}
