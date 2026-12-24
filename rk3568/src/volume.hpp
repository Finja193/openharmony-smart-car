#pragma once

#include <string>
#include <vector>

#include "multifield.hpp"

namespace rk {

// 三维体场：nx × ny × nz 体素。
// 纵向两层：z=0 为地表温度（surfT），z=nz-1 为 1.5m 空气温度（airT），中间线性插值。
struct Volume {
    int nx = 0, ny = 0, nz = 0;
    std::vector<double> data;   // 下标 (k*ny + j)*nx + i
    double vmin = 0.0, vmax = 0.0;
    bool   any = false;
};

// 由多物理量场构建体场；field 目前只接受 airT / surfT（其余场按单层重复）
Volume buildVolume(const MultiField& mf, Field field, int nx = 16, int ny = 16, int nz = 5);

// 序列化成 JSON（网页 3D 切片视图用）
std::string volumeToJson(const Volume& v, Field field);

} // namespace rk
