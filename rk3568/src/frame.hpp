#pragma once

#include <cstdint>
#include <string>

namespace rk {

// 数据帧契约 v1.1（与 Hi3861 侧 net_udp_tx.c 一致）：
// {"v":1,"dev":"h01","seq":12,"ts":1733021000123,
//  "airT":26.41,"airH":58.20,"surfT":-999.0,"lux":412.0,"flag":1}
struct Frame {
    int         v      = 1;
    std::string dev;
    long long   seq    = 0;
    long long   ts     = 0;   // 采集端毫秒时间戳
    double      airT   = 0.0;
    double      airH   = 0.0;
    double      surfT  = -999.0;
    double      lux    = -1.0;
    int         flag   = 0;
    long long   recvMs = 0;   // RK3568 接收时刻（权威时间，见方案"双板时钟不同步"）
    bool        valid  = false;
};

// 协议中的 flag 位
enum : int {
    FLAG_SHT40   = 1 << 0,
    FLAG_BH1750  = 1 << 1,
    FLAG_DS18B20 = 1 << 2,
    FLAG_HCSR04  = 1 << 3,
};

// 多个物理量场（对应方案里的 P1~P4 与衍生量）
enum class Field : int {
    AirT   = 0,   // P1 空气温度 °C
    AirH   = 1,   // P2 相对湿度 %RH
    SurfT  = 2,   // P3 地表温度 °C（DS18B20 未装时为无效）
    Lux    = 3,   // P4 照度 lx
    DeltaT = 4,   // ΔT = surfT - airT（地表辐射受热程度）
    DewT   = 5,   // 露点温度（Magnus 公式，温湿度衍生）
    FeelT  = 6,   // 体感温度（NOAA 热指数）
    AbsH   = 7,   // 绝对湿度 g/m³
    Count  = 8
};

constexpr int FIELD_COUNT = static_cast<int>(Field::Count);

const char* fieldKey(Field f);       // "airT" / "airH" / "surfT" / "lux" / "deltaT"
const char* fieldLabel(Field f);     // 中文显示名
const char* fieldUnit(Field f);      // 单位
Field fieldFromKey(const std::string& key, bool& ok);

// 从一帧取值；无效（传感器未装/坏值）时 valid=false
double fieldValueOf(const Frame& f, Field field, bool& valid);

// 解析一行 JSON。失败返回 valid=false。
Frame parseFrame(const std::string& json, long long recvMs);

// 便于调试：把帧格式化成一行
std::string frameToCsv(const Frame& f);

} // namespace rk
