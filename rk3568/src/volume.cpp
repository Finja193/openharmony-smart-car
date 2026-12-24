#include "volume.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace rk {
namespace {

// IDW 插值：把稀疏网格插成 w×h 密集场
std::vector<double> idw(const Grid3D& g, int w, int h, bool& any)
{
    struct Pt { int r, c; double v; };
    std::vector<Pt> pts;
    for (int r = 0; r < g.rows(); ++r) {
        for (int c = 0; c < g.cols(); ++c) {
            const auto& cell = g.cell(r, c);
            if (cell.has) pts.push_back({r, c, cell.value});
        }
    }
    any = !pts.empty();
    std::vector<double> out(static_cast<size_t>(w * h), 0.0);
    if (!any) return out;

    for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
            double x = (g.cols() - 1) * static_cast<double>(i) / (w - 1);
            double y = (g.rows() - 1) * static_cast<double>(j) / (h - 1);
            double num = 0.0, den = 0.0;
            for (const auto& p : pts) {
                double dx = p.c - x, dy = p.r - y;
                double d2 = dx * dx + dy * dy;
                if (d2 < 1e-9) { num = p.v; den = 1.0; break; }
                double wgt = 1.0 / (d2 * d2);
                num += wgt * p.v;
                den += wgt;
            }
            out[static_cast<size_t>(j * w + i)] = den > 0 ? num / den : 0.0;
        }
    }
    return out;
}

} // namespace

Volume buildVolume(const MultiField& mf, Field field, int nx, int ny, int nz)
{
    Volume v;
    v.nx = nx; v.ny = ny; v.nz = nz;
    v.data.assign(static_cast<size_t>(nx * ny * nz), 0.0);

    if (field == Field::AirT || field == Field::SurfT) {
        bool anyAir = false, anySurf = false;
        std::vector<double> air  = idw(mf.grid(Field::AirT), nx, ny, anyAir);
        std::vector<double> surf = idw(mf.grid(Field::SurfT), nx, ny, anySurf);

        if (!anyAir && !anySurf) return v;
        if (!anySurf) surf = air;          // 没装 DS18B20：底层用空气温度
        if (!anyAir)  air = surf;

        v.any = true;
        for (int k = 0; k < nz; ++k) {
            double t = (nz > 1) ? static_cast<double>(k) / (nz - 1) : 0.0;
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    size_t p = static_cast<size_t>(j * nx + i);
                    v.data[static_cast<size_t>((k * ny + j) * nx + i)] =
                        surf[p] * (1.0 - t) + air[p] * t;
                }
            }
        }
    } else {
        bool any = false;
        std::vector<double> layer = idw(mf.grid(field), nx, ny, any);
        if (!any) return v;
        v.any = true;
        for (int k = 0; k < nz; ++k) {
            for (size_t p = 0; p < layer.size(); ++p) {
                v.data[static_cast<size_t>(k) * layer.size() + p] = layer[p];
            }
        }
    }

    v.vmin = *std::min_element(v.data.begin(), v.data.end());
    v.vmax = *std::max_element(v.data.begin(), v.data.end());
    return v;
}

std::string volumeToJson(const Volume& v, Field field)
{
    std::ostringstream os;
    os << "{";
    os << "\"field\":\"" << fieldKey(field) << "\",";
    os << "\"fieldLabel\":\"" << fieldLabel(field) << "\",";
    os << "\"fieldUnit\":\"" << fieldUnit(field) << "\",";
    os << "\"nx\":" << v.nx << ",\"ny\":" << v.ny << ",\"nz\":" << v.nz << ",";
    os << "\"vmin\":" << v.vmin << ",\"vmax\":" << v.vmax << ",";
    os << "\"any\":" << (v.any ? "true" : "false") << ",";
    os << "\"data\":[";
    for (size_t i = 0; i < v.data.size(); ++i) {
        if (i) os << ",";
        os << v.data[i];
    }
    os << "]}";
    return os.str();
}

} // namespace rk
