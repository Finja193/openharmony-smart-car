#pragma once

#include <string>
#include <vector>

#include "grid.hpp"
#include "queue.hpp"
#include "predict.hpp"

namespace rk {

// 终端界面（不依赖浏览器/显示器）：
// 用 ANSI 真彩色块绘制温度等值线热力图 + 温度趋势/预测折线。
// 通过 hdc shell 运行即可显示；若终端不支持 ANSI 颜色用 mono=true 走字符灰度。
void tuiDraw(const Grid3D& grid,
             const FrameQueue& queue,
             const std::vector<double>& series,
             const ForecastSummary& fs,
             const std::string& predictorName,
             bool mono,
             const std::string& fieldLabel,
             const std::string& fieldUnit);

} // namespace rk
