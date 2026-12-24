// rk3568_bridge —— RK3568 侧软件包入口
//
// 按《采购与设计方案》第十二节的软件模块划分实现：
//   Comm-RX            UDP 接收 + 数据帧解析（udp_rx.cpp / frame.cpp）
//   Queue              时间戳队列与对齐（queue.cpp）
//   Reconstruction/3D  数据驱动的三维网格（grid.cpp）
//   UI & 3D            ① 导出 glTF 2.0 (.glb)；② 内置 HTTP + Canvas 网页界面
//                      （OpenHarmony 4.0 / API 10 没有 ArkGraphics 3D，故用浏览器界面兜底）
//   AI Engine          趋势预测（predict.cpp，可替换为 MindSpore Lite 后端）
//
// 用法示例：
//   ./rk3568_bridge --port 8888 --seconds 60 --grid 5 --out grid.glb --csv frames.csv
//   ./rk3568_bridge --port 8888 --http 8080        # 浏览器打开 http://<IP>:8080/
//   ./rk3568_bridge --sim --sim-seconds 120 --http 8080

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "frame.hpp"
#include "glb.hpp"
#include "grid.hpp"
#include "http.hpp"
#include "multifield.hpp"
#include "predict.hpp"
#include "queue.hpp"
#include "tui.hpp"
#include "udp_rx.hpp"
#include "volume.hpp"

#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

using namespace rk;

namespace {

long long nowMs()
{
#ifdef _WIN32
    return static_cast<long long>(GetTickCount());
#else
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<long long>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
#endif
}

void usage()
{
    std::printf(
        "用法: rk3568_bridge [options]\n"
        "  --port N              UDP 监听端口（默认 8888）\n"
        "  --http N              内置网页端口（默认 8080，0 表示不启用）\n"
        "  --seconds N           运行秒数（默认 60，0 表示一直跑）\n"
        "  --grid N              N x N 网格（默认 5）\n"
        "  --samples-per-cell N  每格收纳多少帧（默认 1）\n"
        "  --out FILE            输出 glb 路径（默认 grid.glb）\n"
        "  --csv FILE            输出 CSV 路径（默认 frames.csv）\n"
        "  --open-ui             启动后在板子上自动打开浏览器界面\n"
        "  --tui                 终端界面（不需要浏览器/显示器）\n"
        "  --mono                --tui 用字符灰度代替 ANSI 颜色\n"
        "  --field KEY           选择物理量场：airT/airH/surfT/lux/deltaT（默认 airT）\n"
        "  --sim                 本地模拟数据（不需要板子）\n"
        "  --sim-seconds N       模拟多少秒的数据（默认 120）\n"
        "  --quiet               只打印摘要\n"
        "  --help                显示本帮助\n");
}

// 生成 /api/state 的 JSON（网页界面用）
std::string buildStateJson(const FrameQueue& queue, const MultiField& mf,
                           Field field, const std::vector<double>& series,
                           const ForecastSummary& fs, const std::string& predictorName)
{
    const Grid3D& grid = mf.grid(field);

    std::ostringstream os;
    os << "{";
    os << "\"field\":\"" << fieldKey(field) << "\",";
    os << "\"fieldLabel\":\"" << fieldLabel(field) << "\",";
    os << "\"fieldUnit\":\"" << fieldUnit(field) << "\",";

    // 可选场列表 + 是否有数据（供前端下拉框）
    os << "\"fields\":[";
    for (int i = 0; i < FIELD_COUNT; ++i) {
        Field f = static_cast<Field>(i);
        const Grid3D& g = mf.grid(f);
        bool has = false;
        for (int r = 0; r < g.rows() && !has; ++r) {
            for (int c = 0; c < g.cols() && !has; ++c) {
                if (g.cell(r, c).has) has = true;
            }
        }
        if (i) os << ",";
        os << "{\"key\":\"" << fieldKey(f) << "\",\"label\":\"" << fieldLabel(f)
           << "\",\"unit\":\"" << fieldUnit(f) << "\",\"has\":" << (has ? "true" : "false") << "}";
    }
    os << "],";

    os << "\"rows\":" << grid.rows() << ",\"cols\":" << grid.cols() << ",";
    os << "\"vmin\":" << grid.vmin() << ",\"vmax\":" << grid.vmax() << ",";
    os << "\"cells\":[";
    for (int r = 0; r < grid.rows(); ++r) {
        for (int c = 0; c < grid.cols(); ++c) {
            const auto& cell = grid.cell(r, c);
            if (r || c) os << ",";
            os << "{\"v\":" << cell.value
               << ",\"h\":" << cell.height
               << ",\"has\":" << (cell.has ? "true" : "false")
               << ",\"col\":["
               << static_cast<int>(cell.color.r * 255) << ","
               << static_cast<int>(cell.color.g * 255) << ","
               << static_cast<int>(cell.color.b * 255) << "]}";
        }
    }
    os << "],\"series\":[";
    for (size_t i = 0; i < series.size(); ++i) {
        if (i) os << ",";
        os << series[i];
    }
    os << "],\"forecast\":[";
    for (size_t i = 0; i < fs.values.size(); ++i) {
        if (i) os << ",";
        os << fs.values[i];
    }
    os << "],\"stats\":{";
    os << "\"current\":" << fs.lastValue << ",";
    os << "\"forecastEnd\":" << fs.endValue << ",";
    os << "\"direction\":\"" << fs.direction << "\",";
    os << "\"frames\":" << queue.count() << ",";
    os << "\"dropped\":" << queue.droppedSeq() << ",";
    os << "\"predictor\":\"" << predictorName << "\"";
    os << "}}";
    return os.str();
}

} // namespace

int main(int argc, char** argv)
{
    int  port = 8888;
    int  httpPort = 8080;
    int  seconds = 60;
    int  gridN = 5;
    int  samplesPerCell = 1;
    bool sim = false;
    int  simSeconds = 120;
    bool quiet = false;
    bool openUi = false;
    bool tui = false;
    bool mono = false;
    Field field = Field::AirT;
    std::string outGlb = "grid.glb";
    std::string outCsv = "frames.csv";

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "缺少参数值: %s\n", name);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--port") port = std::atoi(next("--port"));
        else if (a == "--http") httpPort = std::atoi(next("--http"));
        else if (a == "--seconds") seconds = std::atoi(next("--seconds"));
        else if (a == "--grid") gridN = std::atoi(next("--grid"));
        else if (a == "--samples-per-cell") samplesPerCell = std::atoi(next("--samples-per-cell"));
        else if (a == "--out") outGlb = next("--out");
        else if (a == "--csv") outCsv = next("--csv");
        else if (a == "--sim") sim = true;
        else if (a == "--sim-seconds") simSeconds = std::atoi(next("--sim-seconds"));
        else if (a == "--quiet") quiet = true;
        else if (a == "--open-ui") openUi = true;
        else if (a == "--tui") tui = true;
        else if (a == "--mono") mono = true;
        else if (a == "--field") {
            const char* val = next("--field");
            bool ok = false;
            Field f = fieldFromKey(val, ok);
            if (ok) field = f;
            else std::fprintf(stderr, "未知场: %s（可用: airT/airH/surfT/lux/deltaT）\n", val);
        }
        else if (a == "--help" || a == "-h") { usage(); return 0; }
        else { std::fprintf(stderr, "未知参数: %s\n", a.c_str()); return 2; }
    }

    FrameQueue queue(3600);
    MultiField mf(gridN, gridN);
    LinearPredictor predictor;

    std::ofstream csv(outCsv);
    if (!csv) {
        std::fprintf(stderr, "无法写 CSV: %s\n", outCsv.c_str());
        return 1;
    }
    csv << "recv_ms,seq,dev,airT,airH,surfT,lux,flag,deltaT,dewT,feelT,absH\n";

    HttpServer http;
    if (httpPort > 0) {
        std::string herr;
        if (http.start(httpPort, herr)) {
            std::printf("== 网页界面: http://<本机IP>:%d/ ==\n", httpPort);
#ifndef _WIN32
            if (openUi) {
                // 在板子本地拉起系统浏览器打开界面（设备自带 com.kaihong.browser）
                std::string cmd = "/system/bin/aa start -a MainAbility -b com.kaihong.browser "
                                  "-m entry -U \"http://127.0.0.1:" +
                                  std::to_string(httpPort) + "/\" "
                                  ">/data/local/tmp/ui_launch.log 2>&1 &";
                if (std::system(cmd.c_str()) != 0) {
                    std::printf("[warn] 启动浏览器失败，请手动打开 http://127.0.0.1:%d/\n", httpPort);
                }
            }
#endif
        } else {
            std::fprintf(stderr, "HTTP 启动失败: %s\n", herr.c_str());
        }
    }

    auto serve = [&](const std::string& path) -> std::string {
        if (path == "/" || path == "/index.html") {
            return std::string(webIndexHtml());
        }
        if (path.rfind("/api/state", 0) == 0) {
            Field fld = field;
            size_t qp = path.find("field=");
            if (qp != std::string::npos) {
                std::string key = path.substr(qp + 6);
                size_t amp = key.find('&');
                if (amp != std::string::npos) key = key.substr(0, amp);
                bool ok = false;
                Field f2 = fieldFromKey(key, ok);
                if (ok) fld = f2;
            }
            Grid3D& g = mf.grid(fld);
            g.updateColors();
            std::vector<double> series = queue.series(fld, 300);
            ForecastSummary fs = summarizeForecast(series, predictor, 300);
            return buildStateJson(queue, mf, fld, series, fs, predictor.name());
        }
        if (path.rfind("/api/volume", 0) == 0) {
            Field fld = field;
            size_t qp = path.find("field=");
            if (qp != std::string::npos) {
                std::string key = path.substr(qp + 6);
                size_t amp = key.find('&');
                if (amp != std::string::npos) key = key.substr(0, amp);
                bool ok = false;
                Field f2 = fieldFromKey(key, ok);
                if (ok) fld = f2;
            }
            Volume vol = buildVolume(mf, fld, 16, 16, 5);
            return volumeToJson(vol, fld);
        }
        return std::string();
    };

    auto feed = [&](const Frame& f) {
        queue.push(f);
        mf.assign(f, samplesPerCell);
        csv << frameToCsv(f);
        for (int i = static_cast<int>(Field::DeltaT); i < FIELD_COUNT; ++i) {
            bool ok = false;
            double v = fieldValueOf(f, static_cast<Field>(i), ok);
            csv << "," << (ok ? v : -999.0);
        }
        csv << "\n";
    };

    auto renderTui = [&]() {
        if (!tui) return;
        Grid3D& g = mf.grid(field);
        g.updateColors();
        std::vector<double> s = queue.series(field, 300);
        ForecastSummary f2 = summarizeForecast(s, predictor, 300);
        tuiDraw(g, queue, s, f2, predictor.name(), mono,
                fieldLabel(field), fieldUnit(field));
    };

    if (sim) {
        std::printf("== 模拟模式：生成 %d 帧 ==\n", simSeconds);
        long long t0 = nowMs();
        for (int i = 0; i < simSeconds; ++i) {
            Frame f;
            f.v = 1;
            f.dev = "sim";
            f.seq = i + 1;
            f.ts = 1000LL * (i + 1);
            f.recvMs = nowMs();
            f.airT = 24.0 + 4.0 * std::sin(i / 20.0) + 0.2 * std::sin(i * 0.7);
            f.airH = 55.0 + 10.0 * std::sin(i / 30.0 + 1.0);
            f.surfT = 30.0 + 5.0 * std::sin(i / 18.0 + 0.5);   // 模拟地表温度（演示多场）
            f.lux = 400.0 + 80.0 * std::sin(i / 25.0);
            f.flag = FLAG_SHT40 | FLAG_BH1750 | FLAG_DS18B20;
            f.valid = true;
            feed(f);
            renderTui();
            if (!quiet && (i % 10 == 0)) {
                std::printf("[sim] seq=%4lld airT=%6.2f airH=%6.2f lux=%6.1f\n",
                            f.seq, f.airT, f.airH, f.lux);
            }
            // 模拟模式下也让网页能刷新（按 1 秒节拍，最多跑 simSeconds 秒）
            http.poll(serve);
            if (httpPort > 0 && simSeconds > 30 && i == 30) {
                // 模拟数据一次性生成完，若网页开着可直接看到完整网格；
                // 这里把剩余帧快速灌入，不再按真实时间等待。
            }
            long long target = t0 + 1000LL * (i + 1);
            while (nowMs() < target) {
                http.poll(serve);
                long long wait = target - nowMs();
                if (wait > 20) wait = 20;
#ifdef _WIN32
                Sleep(static_cast<DWORD>(wait));
#else
                timespec ts2{0, static_cast<long>(wait * 1000000L)};
                nanosleep(&ts2, nullptr);
#endif
            }
        }
    } else {
        UdpReceiver rx;
        std::string err;
        if (!rx.open(port, err)) {
            std::fprintf(stderr, "打开 UDP 端口失败: %s\n", err.c_str());
            return 1;
        }
        std::printf("== 监听 UDP:%d，最长 %d 秒（Ctrl+C 结束）==\n", port, seconds);

        long long t0 = nowMs();
        int received = 0;
        while (true) {
            std::string raw;
            if (rx.poll(raw, 50)) {
                Frame f = parseFrame(raw, nowMs());
                if (!f.valid) {
                    if (!quiet) std::printf("[!] 非法帧: %s\n", raw.c_str());
                    continue;
                }
                ++received;
                feed(f);
                renderTui();
                if (!quiet) {
                    std::printf("[rx] seq=%lld airT=%.2f airH=%.2f surfT=%.1f lux=%.1f flag=%d\n",
                                f.seq, f.airT, f.airH, f.surfT, f.lux, f.flag);
                }
            }
            http.poll(serve);
            if (seconds > 0 && nowMs() - t0 > seconds * 1000LL) break;
        }
        rx.close();
        std::printf("== 收到 %d 帧，队列 %zu 帧 ==\n", received, queue.size());
    }

    Grid3D& selGrid = mf.grid(field);
    selGrid.updateColors();
    std::string gerr;
    if (!writeGridGlb(selGrid, outGlb, gerr)) {
        std::fprintf(stderr, "写 glb 失败: %s\n", gerr.c_str());
    } else {
        std::printf("已生成三维模型: %s（%s场）\n", outGlb.c_str(), fieldLabel(field));
    }

    std::vector<double> series = queue.series(field, 300);
    ForecastSummary fs = summarizeForecast(series, predictor, 300);
    std::printf("[%s] 样本数=%zu  当前=%.2f%s  5分钟后=%.2f%s  趋势=%s\n",
                fieldLabel(field), series.size(),
                fs.lastValue, fieldUnit(field), fs.endValue, fieldUnit(field),
                fs.direction.c_str());
    std::printf("预测器: %s\n", predictor.name().c_str());
    std::printf("网格范围: %.2f ~ %.2f\n", selGrid.vmin(), selGrid.vmax());
    std::printf("队列: 总帧=%lld  丢包(跳号)=%lld\n", queue.count(), queue.droppedSeq());

    // 所有场一句话汇总
    for (int i = 0; i < FIELD_COUNT; ++i) {
        Field f = static_cast<Field>(i);
        Grid3D& g = mf.grid(f);
        g.updateColors();
        bool has = false;
        for (int r = 0; r < g.rows() && !has; ++r)
            for (int c = 0; c < g.cols() && !has; ++c)
                if (g.cell(r, c).has) has = true;
        if (has) {
            std::printf("  - %s: %.2f ~ %.2f %s\n", fieldLabel(f), g.vmin(), g.vmax(), fieldUnit(f));
        } else {
            std::printf("  - %s: 无数据\n", fieldLabel(f));
        }
    }
    return 0;
}
