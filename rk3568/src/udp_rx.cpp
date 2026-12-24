#include "udp_rx.hpp"

#include <cstring>

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
using socklen_t = int;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace rk {

UdpReceiver::~UdpReceiver()
{
    close();
}

bool UdpReceiver::open(int port, std::string& err)
{
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { err = "WSAStartup failed"; return false; }
#endif

    fd_ = static_cast<int>(::socket(AF_INET, SOCK_DGRAM, 0));
    if (fd_ < 0) { err = "socket() failed"; return false; }

    int reuse = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR,
                 reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));

    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        err = "bind(" + std::to_string(port) + ") failed";
        close();
        return false;
    }
    return true;
}

void UdpReceiver::close()
{
    if (fd_ >= 0) {
#ifdef _WIN32
        ::closesocket(fd_);
#else
        ::close(fd_);
#endif
        fd_ = -1;
    }
}

bool UdpReceiver::poll(std::string& out, int timeoutMs)
{
    if (fd_ < 0) return false;

    // 用 poll 而不是 select：select 的 FD_SET 宏在新版 OHOS musl 里会调用 __fd_chk，
    // 而设备（API 11）的 libc 没有这个符号，会导致运行时报 "symbol not found"。
#ifdef _WIN32
    WSAPOLLFD pfd;
    pfd.fd = static_cast<SOCKET>(fd_);
    pfd.events = POLLRDNORM;
    pfd.revents = 0;
    int r = ::WSAPoll(&pfd, 1, timeoutMs);
#else
    pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;
    int r = ::poll(&pfd, 1, timeoutMs);
#endif
    if (r <= 0) return false;

    char buf[2048];
    sockaddr_in from;
    socklen_t fromLen = sizeof(from);
    int n = static_cast<int>(::recvfrom(fd_, buf, sizeof(buf) - 1, 0,
                                        reinterpret_cast<sockaddr*>(&from), &fromLen));
    if (n <= 0) return false;
    buf[n] = '\0';
    out.assign(buf, static_cast<size_t>(n));
    return true;
}

} // namespace rk
