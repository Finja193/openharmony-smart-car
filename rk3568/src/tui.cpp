#include "tui.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace rk {
namespace {

// IDW 插值：把网格里的稀疏点插成 w×h 密集场
std::vector<double> denseField(const Grid3D& grid, int w, int h, bool& any)
{
    struct Pt { int r, c; double v; };
    std::vector<Pt> pts;
    for (int r = 0; r < grid.rows(); ++r) {
        for (int c = 0; c < grid.cols(); ++c) {
            const auto& cell = grid.cell(r, c);
            if (cell.has) pts.push_back({r, c, cell.value});
        }
    }
    any = !pts.empty();
    std::vector<double> out(static_cast<size_t>(w * h), 0.0);
    if (!any) return out;

    for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
            double x = (grid.cols() - 1) * static_cast<double>(i) / (w - 1);
            double y = (grid.rows() - 1) * static_cast<double>(j) / (h - 1);
            double num = 0.0, den = 0.0;
            bool exact = false;
            for (const auto& p : pts) {
                double dx = p.c - x, dy = p.r - y;
                double d2 = dx * dx + dy * dy;
                if (d2 < 1e-9) { num = p.v; den = 1.0; exact = true; break; }
                double wgt = 1.0 / (d2 * d2);
                num += wgt * p.v;
                den += wgt;
            }
            out[static_cast<size_t>(j * w + i)] = exact ? num : num / den;
        }
    }
    return out;
}

const char* heatBar(double n, int width, int& used)
{
    // 用半块字符做亮度近似：n 映射到 8 级字符
    static const char* levels[] = {
        " ", "░", "▒", "▓", "█"
    };
    int idx = static_cast<int>(n * 4.999);
    if (idx < 0) idx = 0;
    if (idx > 4) idx = 4;
    used = idx;
    return levels[idx];
}

// 在密集场上画等值线（Marching Squares），只输出点位置
void drawContours(const std::vector<double>& field, int w, int h,
                  double level, std::vector<char>& mask)
{
    for (int j = 0; j < h - 1; ++j) {
        for (int i = 0; i < w - 1; ++i) {
            double a = field[static_cast<size_t>(j * w + i)];
            double b = field[static_cast<size_t>(j * w + i + 1)];
            double c = field[static_cast<size_t>((j + 1) * w + i + 1)];
            double d = field[static_cast<size_t>((j + 1) * w + i)];
            int idx = (a > level ? 1 : 0) | (b > level ? 2 : 0) |
                      (c > level ? 4 : 0) | (d > level ? 8 : 0);
            if (idx == 0 || idx == 15) continue;
            mask[static_cast<size_t>(j * w + i)] = 1;
        }
    }
}

} // namespace

void tuiDraw(const Grid3D& grid,
             const FrameQueue& queue,
             const std::vector<double>& series,
             const ForecastSummary& fs,
             const std::string& predictorName,
             bool mono,
             const std::string& fieldLabel,
             const std::string& fieldUnit)
{
    const int W = 56, H = 20;   // 热力图分辨率（字符）

    bool any = false;
    std::vector<double> field = denseField(grid, W, H, any);

    // 值域
    double lo = 0, hi = 0;
    bool first = true;
    for (int r = 0; r < grid.rows(); ++r) {
        for (int c = 0; c < grid.cols(); ++c) {
            const auto& cell = grid.cell(r, c);
            if (!cell.has) continue;
            if (first) { lo = hi = cell.value; first = false; }
            if (cell.value < lo) lo = cell.value;
            if (cell.value > hi) hi = cell.value;
        }
    }

    // 等值线掩码（取 3 条）
    std::vector<char> contour(static_cast<size_t>(W * H), 0);
    if (any && hi - lo > 1e-6) {
        for (int k = 1; k <= 3; ++k) {
            drawContours(field, W, H, lo + (hi - lo) * k / 4.0, contour);
        }
    }

    // 清屏 + 标题
    std::printf("\x1b[2J\x1b[H");
    std::printf("RK3568 %s场  [%s]  当前 %.2f%s  5分钟后 %.2f%s (%s)  帧 %lld  丢 %lld  %s\n",
                fieldLabel.c_str(), predictorName.c_str(),
                fs.lastValue, fieldUnit.c_str(), fs.endValue, fieldUnit.c_str(),
                fs.direction.c_str(), queue.count(), queue.droppedSeq(),
                any ? "" : "等待数据...");
    std::printf("%s范围 %.2f ~ %.2f%s    等值线: 3 条    颜色: %s\n",
                fieldLabel.c_str(), lo, hi, fieldUnit.c_str(),
                mono ? "字符灰度" : "ANSI 真彩色");

    // 热力图
    for (int j = 0; j < H; ++j) {
        for (int i = 0; i < W; ++i) {
            double v = field[static_cast<size_t>(j * W + i)];
            double n = (hi - lo > 1e-6) ? (v - lo) / (hi - lo) : 0.5;
            if (n < 0) n = 0; if (n > 1) n = 1;

            if (mono) {
                int idx = 0;
                const char* ch = heatBar(n, 1, idx);
                if (contour[static_cast<size_t>(j * W + i)]) ch = "+";
                std::fputs(ch, stdout);
            } else {
                Rgb c = heatColor(n);
                int r = static_cast<int>(c.r * 255);
                int g = static_cast<int>(c.g * 255);
                int b = static_cast<int>(c.b * 255);
                if (contour[static_cast<size_t>(j * W + i)]) {
                    std::printf("\x1b[38;2;255;255;255m+\x1b[0m");
                } else {
                    std::printf("\x1b[48;2;%d;%d;%dm ", r, g, b);
                }
            }
        }
        if (!mono) std::printf("\x1b[0m");
        std::printf("\n");
    }

    // 温度趋势 + 预测折线
    std::vector<double> all = series;
    for (double v : fs.values) all.push_back(v);
    const int CW = 56, CH = 8;
    std::printf("\n温度趋势（左=历史，右=预测）\n");
    if (all.size() >= 2) {
        double mn = all[0], mx = all[0];
        for (double v : all) { if (v < mn) mn = v; if (v > mx) mx = v; }
        if (mx - mn < 0.5) { mx += 0.5; mn -= 0.5; }

        std::vector<std::string> rows(CH, std::string(CW, ' '));
        size_t n = all.size();
        for (int i = 0; i < CW; ++i) {
            size_t idx = n * i / CW;
            if (idx >= n) idx = n - 1;
            double v = all[idx];
            int row = static_cast<int>((1.0 - (v - mn) / (mx - mn)) * (CH - 1));
            if (row < 0) row = 0; if (row >= CH) row = CH - 1;
            rows[static_cast<size_t>(row)][static_cast<size_t>(i)] = '*';
        }
        for (int r = 0; r < CH; ++r) {
            std::printf("%s\n", rows[static_cast<size_t>(r)].c_str());
        }
        std::printf("最高 %.2f / 最低 %.2f°C\n", mx, mn);
    } else {
        std::printf("（数据不足）\n");
    }
    std::printf("\x1b[0m");
    std::fflush(stdout);
}

} // namespace rk
