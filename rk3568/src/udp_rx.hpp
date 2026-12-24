#pragma once

#include <string>

namespace rk {

// UDP 接收（Comm-RX 模块）。跨平台：Windows 用 winsock，设备端用 BSD socket。
class UdpReceiver {
public:
    UdpReceiver() = default;
    ~UdpReceiver();

    bool open(int port, std::string& err);
    void close();
    bool isOpen() const { return fd_ >= 0; }

    // 等待最多 timeoutMs 毫秒收一个数据报；收到返回 true 并写入 out
    bool poll(std::string& out, int timeoutMs);

private:
    int fd_ = -1;
};

} // namespace rk
