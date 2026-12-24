#include "frame.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace rk {
namespace {

// 在 JSON 里定位 "key" 后面的值，返回值的起始下标；找不到返回 npos
size_t valuePos(const std::string& s, const char* key)
{
    std::string pat = std::string("\"") + key + "\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return std::string::npos;
    p = s.find(':', p + pat.size());
    if (p == std::string::npos) return std::string::npos;
    ++p;
    while (p < s.size() && std::isspace(static_cast<unsigned char>(s[p]))) ++p;
    return p;
}

bool getNumber(const std::string& s, const char* key, double& out)
{
    size_t p = valuePos(s, key);
    if (p == std::string::npos || p >= s.size()) return false;
    char* end = nullptr;
    out = std::strtod(s.c_str() + p, &end);
    return end != s.c_str() + p;
}

bool getInt(const std::string& s, const char* key, long long& out)
{
    double d = 0.0;
    if (!getNumber(s, key, d)) return false;
    out = static_cast<long long>(d + (d >= 0 ? 0.5 : -0.5));
    return true;
}

bool getString(const std::string& s, const char* key, std::string& out)
{
    size_t p = valuePos(s, key);
    if (p == std::string::npos || p >= s.size() || s[p] != '"') return false;
    size_t q = s.find('"', p + 1);
    if (q == std::string::npos) return false;
    out = s.substr(p + 1, q - p - 1);
    return true;
}

} // namespace

Frame parseFrame(const std::string& json, long long recvMs)
{
    Frame f;
    f.recvMs = recvMs;

    long long tmp = 0;
    if (!getInt(json, "seq", f.seq) || !getInt(json, "ts", f.ts)) {
        return f;  // 必需字段缺失，视为无效帧
    }
    if (!getNumber(json, "airT", f.airT) || !getNumber(json, "airH", f.airH)) {
        return f;
    }

    if (getInt(json, "v", tmp)) f.v = static_cast<int>(tmp);
    if (getInt(json, "flag", tmp)) f.flag = static_cast<int>(tmp);
    double d = 0.0;
    if (getNumber(json, "surfT", d)) f.surfT = d;
    if (getNumber(json, "lux", d)) f.lux = d;
    if (!getString(json, "dev", f.dev)) f.dev = "unknown";

    f.valid = true;
    return f;
}

std::string frameToCsv(const Frame& f)
{
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "%lld,%lld,%s,%.2f,%.2f,%.1f,%.1f,%d",
                  f.recvMs, f.seq, f.dev.c_str(),
                  f.airT, f.airH, f.surfT, f.lux, f.flag);
    return buf;
}

const char* fieldKey(Field f)
{
    switch (f) {
        case Field::AirT:   return "airT";
        case Field::AirH:   return "airH";
        case Field::SurfT:  return "surfT";
        case Field::Lux:    return "lux";
        case Field::DeltaT: return "deltaT";
        case Field::DewT:   return "dewT";
        case Field::FeelT:  return "feelT";
        case Field::AbsH:   return "absH";
        default:            return "airT";
    }
}

const char* fieldLabel(Field f)
{
    switch (f) {
        case Field::AirT:   return "空气温度";
        case Field::AirH:   return "相对湿度";
        case Field::SurfT:  return "地表温度";
        case Field::Lux:    return "照度";
        case Field::DeltaT: return "地表-气温差";
        case Field::DewT:   return "露点温度";
        case Field::FeelT:  return "体感温度";
        case Field::AbsH:   return "绝对湿度";
        default:            return "空气温度";
    }
}

const char* fieldUnit(Field f)
{
    switch (f) {
        case Field::AirT:   return "°C";
        case Field::AirH:   return "%RH";
        case Field::SurfT:  return "°C";
        case Field::Lux:    return "lx";
        case Field::DeltaT: return "°C";
        case Field::DewT:   return "°C";
        case Field::FeelT:  return "°C";
        case Field::AbsH:   return "g/m³";
        default:            return "";
    }
}

Field fieldFromKey(const std::string& key, bool& ok)
{
    ok = true;
    if (key == "airT")   return Field::AirT;
    if (key == "airH")   return Field::AirH;
    if (key == "surfT")  return Field::SurfT;
    if (key == "lux")    return Field::Lux;
    if (key == "deltaT") return Field::DeltaT;
    if (key == "dewT")   return Field::DewT;
    if (key == "feelT")  return Field::FeelT;
    if (key == "absH")   return Field::AbsH;
    ok = false;
    return Field::AirT;
}

namespace {

// 露点温度（Magnus 公式）
double dewPoint(double t, double rh)
{
    if (rh <= 0.0) rh = 0.01;
    if (rh > 100.0) rh = 100.0;
    const double a = 17.62, b = 243.12;
    double gamma = std::log(rh / 100.0) + a * t / (b + t);
    return b * gamma / (a - gamma);
}

// 体感温度（NOAA 热指数，简化版）
double heatIndex(double t, double rh)
{
    if (t < 20.0) return t;          // 低温不适用热指数，直接返回气温
    double tf = t * 9.0 / 5.0 + 32.0;
    double hi = -42.379 + 2.04901523 * tf + 10.14333127 * rh
              - 0.22475541 * tf * rh - 0.00683783 * tf * tf
              - 0.05481717 * rh * rh + 0.00122874 * tf * tf * rh
              + 0.00085282 * tf * rh * rh - 0.00000199 * tf * tf * rh * rh;
    return (hi - 32.0) * 5.0 / 9.0;
}

// 绝对湿度 g/m³（由温度与相对湿度计算）
double absHumidity(double t, double rh)
{
    double es = 6.112 * std::exp(17.67 * t / (t + 243.5));
    return es * rh * 2.1674 / (273.15 + t);
}

} // namespace

double fieldValueOf(const Frame& f, Field field, bool& valid)
{
    valid = true;
    const bool hasTH = (f.flag & FLAG_SHT40) != 0;
    switch (field) {
        case Field::AirT:
            if (!hasTH) { valid = false; return 0.0; }
            return f.airT;
        case Field::AirH:
            if (!hasTH) { valid = false; return 0.0; }
            return f.airH;
        case Field::SurfT:
            if (!(f.flag & FLAG_DS18B20) || f.surfT <= -900.0) { valid = false; return 0.0; }
            return f.surfT;
        case Field::Lux:
            if (!(f.flag & FLAG_BH1750) || f.lux < 0.0) { valid = false; return 0.0; }
            return f.lux;
        case Field::DeltaT: {
            if (!(f.flag & FLAG_DS18B20) || f.surfT <= -900.0) { valid = false; return 0.0; }
            return f.surfT - f.airT;
        }
        case Field::DewT:
            if (!hasTH) { valid = false; return 0.0; }
            return dewPoint(f.airT, f.airH);
        case Field::FeelT:
            if (!hasTH) { valid = false; return 0.0; }
            return heatIndex(f.airT, f.airH);
        case Field::AbsH:
            if (!hasTH) { valid = false; return 0.0; }
            return absHumidity(f.airT, f.airH);
        default:
            valid = false;
            return 0.0;
    }
}

} // namespace rk
