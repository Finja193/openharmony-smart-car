#include "grid.hpp"

#include <algorithm>
#include <cmath>

namespace rk {

Rgb heatColor(double n)
{
    if (n < 0.0) n = 0.0;
    if (n > 1.0) n = 1.0;

    // 蓝 → 青 → 绿 → 黄 → 红
    struct Stop { double pos; float r, g, b; };
    static const Stop stops[] = {
        {0.00, 0.00f, 0.00f, 1.00f},
        {0.25, 0.00f, 1.00f, 1.00f},
        {0.50, 0.00f, 1.00f, 0.00f},
        {0.75, 1.00f, 1.00f, 0.00f},
        {1.00, 1.00f, 0.00f, 0.00f},
    };
    const int n_stops = 5;
    for (int i = 1; i < n_stops; ++i) {
        if (n <= stops[i].pos) {
            double t = (n - stops[i - 1].pos) / (stops[i].pos - stops[i - 1].pos);
            Rgb c;
            c.r = static_cast<float>(stops[i - 1].r + (stops[i].r - stops[i - 1].r) * t);
            c.g = static_cast<float>(stops[i - 1].g + (stops[i].g - stops[i - 1].g) * t);
            c.b = static_cast<float>(stops[i - 1].b + (stops[i].b - stops[i - 1].b) * t);
            return c;
        }
    }
    Rgb c;
    c.r = stops[n_stops - 1].r;
    c.g = stops[n_stops - 1].g;
    c.b = stops[n_stops - 1].b;
    return c;
}

Grid3D::Grid3D(int rows, int cols) : rows_(rows), cols_(cols), cells_(static_cast<size_t>(rows * cols)) {}

void Grid3D::assign(const Frame& f, int samplesPerCell)
{
    long long idx = indexFor(f.seq, samplesPerCell);
    if (idx < 0) return;

    Cell& c = cells_[static_cast<size_t>(idx)];
    c.value = f.airT;
    c.hash = f.airH;
    c.has = true;
    nextIndex_ = idx + 1;
}

long long Grid3D::indexFor(long long seq, int samplesPerCell) const
{
    if (samplesPerCell < 1) samplesPerCell = 1;
    int total = rows_ * cols_;
    if (total <= 0) return -1;
    long long idx = (seq / samplesPerCell) % total;
    if (idx < 0) idx += total;
    return idx;
}

void Grid3D::setCell(long long idx, double value, bool has)
{
    if (idx < 0 || idx >= static_cast<long long>(cells_.size())) return;
    Cell& c = cells_[static_cast<size_t>(idx)];
    c.value = value;
    c.has = has;
}

void Grid3D::updateColors()
{
    double lo = 0.0, hi = 0.0;
    bool first = true;
    for (const auto& c : cells_) {
        if (!c.has) continue;
        if (first) { lo = hi = c.value; first = false; }
        lo = std::min(lo, c.value);
        hi = std::max(hi, c.value);
    }
    if (first) return;
    if (hi - lo < 1e-6) { hi = lo + 1.0; }
    vmin_ = lo;
    vmax_ = hi;

    for (auto& c : cells_) {
        if (!c.has) continue;
        double n = (c.value - lo) / (hi - lo);
        c.color = heatColor(n);
        c.height = 0.15 + 0.85 * n;   // 0.15 起步，避免没数据的格子高度为 0
    }
}

} // namespace rk
