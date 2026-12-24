#include "predict.hpp"

#include <algorithm>
#include <cmath>

namespace rk {

std::vector<double> LinearPredictor::predict(const std::vector<double>& series, int horizon)
{
    std::vector<double> out;
    if (series.empty() || horizon <= 0) return out;

    // 用最近最多 120 个点拟合
    size_t n = std::min<size_t>(series.size(), 120);
    size_t start = series.size() - n;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (size_t i = 0; i < n; ++i) {
        double x = static_cast<double>(i);
        double y = series[start + i];
        sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    double denom = static_cast<double>(n) * sxx - sx * sx;
    double a = 0.0, b = 0.0;
    if (std::fabs(denom) > 1e-9) {
        a = (static_cast<double>(n) * sxy - sx * sy) / denom;
        b = (sy - a * sx) / static_cast<double>(n);
    } else {
        b = sy / static_cast<double>(n);
    }

    // 从最后一个已知点之后开始外推
    double last = series.back();
    double fittedLast = a * (static_cast<double>(n) - 1) + b;
    double offset = last - fittedLast;   // 让预测从当前值连续出发

    out.reserve(static_cast<size_t>(horizon));
    for (int k = 1; k <= horizon; ++k) {
        double x = static_cast<double>(n - 1) + k;
        out.push_back(a * x + b + offset);
    }
    return out;
}

std::vector<double> MovingAveragePredictor::predict(const std::vector<double>& series, int horizon)
{
    std::vector<double> out;
    if (series.empty() || horizon <= 0) return out;
    size_t n = std::min(window_ ? window_ : 1, series.size());
    double sum = 0.0;
    for (size_t i = series.size() - n; i < series.size(); ++i) sum += series[i];
    double avg = sum / static_cast<double>(n);
    out.assign(static_cast<size_t>(horizon), avg);
    return out;
}

ForecastSummary summarizeForecast(const std::vector<double>& series,
                                  IPredictor& predictor,
                                  int horizonSamples)
{
    ForecastSummary s;
    if (series.empty()) {
        s.direction = "无数据";
        return s;
    }
    s.lastValue = series.back();
    s.values = predictor.predict(series, horizonSamples);
    if (!s.values.empty()) {
        s.endValue = s.values.back();
        s.delta = s.endValue - s.lastValue;
        s.slopePerSample = s.delta / static_cast<double>(s.values.size());
        if (s.delta > 0.5) s.direction = "上升";
        else if (s.delta < -0.5) s.direction = "下降";
        else s.direction = "平稳";
    }
    return s;
}

} // namespace rk
