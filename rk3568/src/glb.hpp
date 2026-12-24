#pragma once

#include <string>

#include "grid.hpp"

namespace rk {

// 把网格写成 glTF 2.0 二进制（.glb），每个格子一个彩色柱体，
// 可直接用任何 glTF 查看器打开，也可作为后续 ArkGraphics 3D 的模型输入。
bool writeGridGlb(const Grid3D& grid, const std::string& path, std::string& err);

} // namespace rk
