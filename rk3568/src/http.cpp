#include "http.hpp"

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

HttpServer::~HttpServer() { stop(); }

bool HttpServer::start(int port, std::string& err)
{
#ifdef _WIN32
    { WSADATA wsa; WSAStartup(MAKEWORD(2, 2), &wsa); }
#endif
    fd_ = static_cast<int>(::socket(AF_INET, SOCK_STREAM, 0));
    if (fd_ < 0) { err = "socket() failed"; return false; }

    int on = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR,
                 reinterpret_cast<const char*>(&on), sizeof(on));

    sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));

    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        err = "bind(" + std::to_string(port) + ") failed";
        stop();
        return false;
    }
    if (::listen(fd_, 4) != 0) {
        err = "listen failed";
        stop();
        return false;
    }
    return true;
}

void HttpServer::stop()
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

void HttpServer::poll(const Handler& h)
{
    if (fd_ < 0) return;

    // 同样用 poll 替代 select（见 udp_rx.cpp 的说明）
#ifdef _WIN32
    WSAPOLLFD pfd;
    pfd.fd = static_cast<SOCKET>(fd_);
    pfd.events = POLLRDNORM;
    pfd.revents = 0;
    if (::WSAPoll(&pfd, 1, 0) <= 0) return;
#else
    pollfd pfd;
    pfd.fd = fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;
    if (::poll(&pfd, 1, 0) <= 0) return;
#endif

    sockaddr_in cli;
    socklen_t cliLen = sizeof(cli);
    int cfd = static_cast<int>(::accept(fd_, reinterpret_cast<sockaddr*>(&cli), &cliLen));
    if (cfd < 0) return;

    char req[2048];
    int n = static_cast<int>(::recv(cfd, req, sizeof(req) - 1, 0));
    if (n <= 0) {
#ifdef _WIN32
        ::closesocket(cfd);
#else
        ::close(cfd);
#endif
        return;
    }
    req[n] = '\0';

    std::string path = "/";
    std::string request(req);
    size_t sp1 = request.find(' ');
    if (sp1 != std::string::npos) {
        size_t sp2 = request.find(' ', sp1 + 1);
        if (sp2 != std::string::npos) {
            path = request.substr(sp1 + 1, sp2 - sp1 - 1);
        }
    }

    std::string body = h(path);
    bool is404 = body.empty();
    if (is404) body = "not found";

    std::string contentType = "text/html; charset=utf-8";
    if (path.rfind("/api/", 0) == 0) contentType = "application/json; charset=utf-8";

    std::string head;
    head += "HTTP/1.1 ";
    head += is404 ? "404 Not Found\r\n" : "200 OK\r\n";
    head += "Content-Type: " + contentType + "\r\n";
    head += "Cache-Control: no-store\r\n";
    head += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    head += "Connection: close\r\n\r\n";

    std::string resp = head + body;
    ::send(cfd, resp.data(), static_cast<int>(resp.size()), 0);

#ifdef _WIN32
    ::closesocket(cfd);
#else
    ::close(cfd);
#endif
}

} // namespace rk
