#pragma once

#include <vector>

#include "frame.hpp"
#include "grid.hpp"

namespace rk {

// 多个物理量场：airT / airH / surfT / lux / deltaT / dewT / feelT / absH
// 每帧同时更新全部场，共享同一个格子下标（seq 决定）。
class MultiField {
public:
    MultiField(int rows, int cols);

    int rows() const { return rows_; }
    int cols() const { return cols_; }

    void assign(const Frame& f, int samplesPerCell);

    Grid3D&       grid(Field f)       { return grids_[static_cast<size_t>(f)]; }
    const Grid3D& grid(Field f) const { return grids_[static_cast<size_t>(f)]; }

private:
    int    rows_, cols_;
    std::vector<Grid3D> grids_;
};

} // namespace rk
