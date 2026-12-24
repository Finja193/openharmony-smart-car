#pragma once

#include <cstdint>
#include <vector>

#include "frame.hpp"

namespace rk {

struct Rgb {
    float r = 0.0f, g = 0.0f, b = 0.0f;
};

// 热力配色：0=蓝（低）→ 青 → 绿 → 黄 → 红（高）
Rgb heatColor(double norm01);

// 三维网格：rows × cols 个格子，每个格子记录一个环境参数值与高度/颜色
class Grid3D {
public:
    Grid3D(int rows, int cols);

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int cells() const { return rows_ * cols_; }

    // 把一帧数据按 seq 顺序分配到格子里（每 samplesPerCell 帧推进一格）
    void assign(const Frame& f, int samplesPerCell);

    // 按 seq 算格子下标（多物理量场用同一个下标）
    long long indexFor(long long seq, int samplesPerCell) const;

    // 直接写某格（多物理量场用）
    void setCell(long long idx, double value, bool has);

    // 把格子里的值映射成颜色与高度；按当前值域自动归一化
    void updateColors();

    // 获取格子
    struct Cell {
        double value = 0.0;   // 温度值
        double hash  = 0.0;   // 湿度（备用）
        double height = 0.0;  // 归一化高度 [0,1]
        Rgb    color;
        bool   has = false;
    };
    const Cell& cell(int r, int c) const { return cells_[r * cols_ + c]; }

    double vmin() const { return vmin_; }
    double vmax() const { return vmax_; }

private:
    int rows_, cols_;
    std::vector<Cell> cells_;
    double vmin_ = 0.0, vmax_ = 0.0;
    long long nextIndex_ = 0;
};

} // namespace rk
