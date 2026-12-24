#pragma once

#include <functional>
#include <string>

namespace rk {

// 极简 HTTP 服务器：只处理 GET，Connection: close。
// 用于在 RK3568（OpenHarmony 4.0 / API 10）上提供浏览器可访问的界面，
// 避免依赖 ArkGraphics 3D（该能力 API 12 起才有）。
class HttpServer {
public:
    // handler(path) 返回响应体；如果返回空字符串则回 404
    using Handler = std::function<std::string(const std::string& path)>;

    HttpServer() = default;
    ~HttpServer();

    bool start(int port, std::string& err);
    void stop();

    // 非阻塞：最多处理一次待处理连接
    void poll(const Handler& h);

private:
    int fd_ = -1;
};

// 内置页面（HTML + Canvas 渲染，无外部依赖）
const char* webIndexHtml();

} // namespace rk
