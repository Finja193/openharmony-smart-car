#pragma once

#include <deque>
#include "sync.hpp"
#include <string>
#include <vector>

#include "frame.hpp"

namespace rk {

// 时间戳队列：保存最近的帧，支持按时间做"最近邻"对齐
// （方案里"双板时钟不同步"的应对：以 RK3568 接收时间为权威时间）
class FrameQueue {
public:
    explicit FrameQueue(size_t maxSize = 3600);

    void push(const Frame& f);
    size_t size() const;

    // 取所有帧的快照（按进入顺序）
    std::vector<Frame> snapshot() const;

    // 按 seq 找最近邻
    bool findNearestBySeq(long long seq, Frame& out) const;

    // 取最近 n 帧的某个字段序列（用于预测/作图）
    std::vector<double> seriesAirT(size_t n) const;
    std::vector<double> seriesAirH(size_t n) const;
    std::vector<double> seriesLux(size_t n) const;

    // 通用：按 Field 取最近 n 帧有效值（跳过无效帧）
    std::vector<double> series(Field f, size_t n) const;

    // 统计信息
    long long lastSeq() const;
    long long lastRecvMs() const;
    long long count() const;
    long long droppedSeq() const;   // 跳号的累计量

private:
    mutable rk::Mutex   mtx_;
    std::deque<Frame>    frames_;
    size_t               maxSize_;
    long long            total_ = 0;
    long long            lastSeq_ = -1;
    long long            dropped_ = 0;
};

} // namespace rk
