#pragma once

#include <string>
#include <vector>

namespace rk {

// 趋势预测接口（方案里的 AI Engine 模块）。
// 第一版：线性回归 + 移动平均，纯 CPU、无依赖。
// 后续可替换为 MindSpore Lite 后端（实现同一接口即可）。
class IPredictor {
public:
    virtual ~IPredictor() = default;

    // series: 历史序列（等间隔）；horizon: 未来要预测的点数
    virtual std::vector<double> predict(const std::vector<double>& series, int horizon) = 0;
    virtual std::string name() const = 0;
};

// 线性回归外推：拟合 y = a*x + b，再向前推进 horizon 步
class LinearPredictor : public IPredictor {
public:
    std::vector<double> predict(const std::vector<double>& series, int horizon) override;
    std::string name() const override { return "linear-regression"; }
};

// 移动平均（窗口可调）：用最后 w 个点的均值做预测基线
class MovingAveragePredictor : public IPredictor {
public:
    explicit MovingAveragePredictor(size_t window = 10) : window_(window) {}
    std::vector<double> predict(const std::vector<double>& series, int horizon) override;
    std::string name() const override { return "moving-average"; }

private:
    size_t window_;
};

// 便捷：给一帧序列做 5 分钟（300 秒 @1Hz）预测，并返回趋势方向的文字描述
struct ForecastSummary {
    std::vector<double> values;
    double slopePerSample = 0.0;
    double lastValue = 0.0;
    double endValue = 0.0;
    double delta = 0.0;
    std::string direction;   // "上升" / "下降" / "平稳"
};

ForecastSummary summarizeForecast(const std::vector<double>& series,
                                  IPredictor& predictor,
                                  int horizonSamples);

} // namespace rk
