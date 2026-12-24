#include "queue.hpp"

#include <algorithm>

namespace rk {

FrameQueue::FrameQueue(size_t maxSize) : maxSize_(maxSize) {}

void FrameQueue::push(const Frame& f)
{
    rk::LockGuard lk(mtx_);
    if (lastSeq_ >= 0 && f.seq > lastSeq_ + 1) {
        dropped_ += (f.seq - lastSeq_ - 1);
    }
    if (f.seq > lastSeq_) lastSeq_ = f.seq;
    frames_.push_back(f);
    ++total_;
    while (frames_.size() > maxSize_) frames_.pop_front();
}

size_t FrameQueue::size() const
{
    rk::LockGuard lk(mtx_);
    return frames_.size();
}

std::vector<Frame> FrameQueue::snapshot() const
{
    rk::LockGuard lk(mtx_);
    return std::vector<Frame>(frames_.begin(), frames_.end());
}

bool FrameQueue::findNearestBySeq(long long seq, Frame& out) const
{
    rk::LockGuard lk(mtx_);
    if (frames_.empty()) return false;
    long long best = -1;
    long long bestDiff = 0;
    for (size_t i = 0; i < frames_.size(); ++i) {
        long long d = frames_[i].seq - seq;
        if (d < 0) d = -d;
        if (best < 0 || d < bestDiff) { best = static_cast<long long>(i); bestDiff = d; }
    }
    out = frames_[static_cast<size_t>(best)];
    return true;
}

static std::vector<double> tailSeries(const std::deque<Frame>& frames, size_t n,
                                      double (*getter)(const Frame&))
{
    size_t take = std::min(n, frames.size());
    std::vector<double> out;
    out.reserve(take);
    for (size_t i = frames.size() - take; i < frames.size(); ++i) {
        out.push_back(getter(frames[i]));
    }
    return out;
}

std::vector<double> FrameQueue::seriesAirT(size_t n) const
{
    rk::LockGuard lk(mtx_);
    return tailSeries(frames_, n, [](const Frame& f) { return f.airT; });
}

std::vector<double> FrameQueue::seriesAirH(size_t n) const
{
    rk::LockGuard lk(mtx_);
    return tailSeries(frames_, n, [](const Frame& f) { return f.airH; });
}

std::vector<double> FrameQueue::seriesLux(size_t n) const
{
    rk::LockGuard lk(mtx_);
    return tailSeries(frames_, n, [](const Frame& f) { return f.lux; });
}

std::vector<double> FrameQueue::series(Field f, size_t n) const
{
    rk::LockGuard lk(mtx_);
    std::vector<double> out;
    size_t take = std::min(n, frames_.size());
    out.reserve(take);
    for (size_t i = frames_.size() - take; i < frames_.size(); ++i) {
        bool valid = false;
        double v = fieldValueOf(frames_[i], f, valid);
        if (valid) out.push_back(v);
    }
    return out;
}

long long FrameQueue::lastSeq() const
{
    rk::LockGuard lk(mtx_);
    return lastSeq_;
}

long long FrameQueue::lastRecvMs() const
{
    rk::LockGuard lk(mtx_);
    return frames_.empty() ? 0 : frames_.back().recvMs;
}

long long FrameQueue::count() const
{
    rk::LockGuard lk(mtx_);
    return total_;
}

long long FrameQueue::droppedSeq() const
{
    rk::LockGuard lk(mtx_);
    return dropped_;
}

} // namespace rk
