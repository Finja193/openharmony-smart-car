#include "glb.hpp"

#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

namespace rk {
namespace {

struct Vec3 { float x, y, z; };

void appendBytes(std::vector<uint8_t>& buf, const void* data, size_t len)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    buf.insert(buf.end(), p, p + len);
}

} // namespace

bool writeGridGlb(const Grid3D& grid, const std::string& path, std::string& err)
{
    const int rows = grid.rows();
    const int cols = grid.cols();
    if (rows <= 0 || cols <= 0) { err = "empty grid"; return false; }

    const float half = 0.4f;
    const float heightScale = 2.0f;

    std::vector<float> positions;
    std::vector<float> colors;
    std::vector<uint32_t> indices;

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const auto& cell = grid.cell(r, c);
            float cx = static_cast<float>(c) - (cols - 1) * 0.5f;
            float cz = static_cast<float>(r) - (rows - 1) * 0.5f;
            float h = cell.has ? static_cast<float>(cell.height) * heightScale : 0.05f;
            Rgb col = cell.has ? cell.color : Rgb{0.15f, 0.15f, 0.15f};

            float x0 = cx - half, x1 = cx + half;
            float z0 = cz - half, z1 = cz + half;

            uint32_t base = static_cast<uint32_t>(positions.size() / 3);

            // 底面 4 点 + 顶面 4 点
            Vec3 v[8] = {
                {x0, 0.0f, z0}, {x1, 0.0f, z0}, {x1, 0.0f, z1}, {x0, 0.0f, z1},
                {x0, h,    z0}, {x1, h,    z0}, {x1, h,    z1}, {x0, h,    z1},
            };
            for (int i = 0; i < 8; ++i) {
                positions.push_back(v[i].x);
                positions.push_back(v[i].y);
                positions.push_back(v[i].z);
                colors.push_back(col.r);
                colors.push_back(col.g);
                colors.push_back(col.b);
            }

            // 12 个三角形（底面、顶面、四个侧面）
            const uint32_t idx[36] = {
                base + 0, base + 1, base + 2,  base + 0, base + 2, base + 3,   // 底
                base + 4, base + 6, base + 5,  base + 4, base + 7, base + 6,   // 顶
                base + 0, base + 4, base + 5,  base + 0, base + 5, base + 1,   // 前
                base + 1, base + 5, base + 6,  base + 1, base + 6, base + 2,   // 右
                base + 2, base + 6, base + 7,  base + 2, base + 7, base + 3,   // 后
                base + 3, base + 7, base + 4,  base + 3, base + 4, base + 0,   // 左
            };
            indices.insert(indices.end(), idx, idx + 36);
        }
    }

    // 计算 POSITION 的 min/max（glTF 规范要求）
    float pmin[3] = {1e9f, 1e9f, 1e9f};
    float pmax[3] = {-1e9f, -1e9f, -1e9f};
    for (size_t i = 0; i + 2 < positions.size(); i += 3) {
        for (int k = 0; k < 3; ++k) {
            pmin[k] = std::min(pmin[k], positions[i + k]);
            pmax[k] = std::max(pmax[k], positions[i + k]);
        }
    }

    const size_t posBytes = positions.size() * sizeof(float);
    const size_t colBytes = colors.size() * sizeof(float);
    const size_t idxBytes = indices.size() * sizeof(uint32_t);

    std::vector<uint8_t> bin;
    appendBytes(bin, positions.data(), posBytes);
    appendBytes(bin, colors.data(), colBytes);
    appendBytes(bin, indices.data(), idxBytes);

    const size_t posOff = 0;
    const size_t colOff = posBytes;
    const size_t idxOff = posBytes + colBytes;

    char json[2048];
    std::snprintf(json, sizeof(json),
        "{\"asset\":{\"version\":\"2.0\",\"generator\":\"rk3568_bridge\"},"
        "\"scene\":0,\"scenes\":[{\"nodes\":[0]}],"
        "\"nodes\":[{\"mesh\":0,\"name\":\"env_grid\"}],"
        "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"COLOR_0\":1},"
        "\"indices\":2,\"material\":0,\"mode\":4}]}],"
        "\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,1,1,1],"
        "\"metallicFactor\":0.0,\"roughnessFactor\":1.0},\"doubleSided\":true}],"
        "\"accessors\":["
        "{\"bufferView\":0,\"componentType\":5126,\"count\":%zu,\"type\":\"VEC3\","
        "\"min\":[%f,%f,%f],\"max\":[%f,%f,%f]},"
        "{\"bufferView\":1,\"componentType\":5126,\"count\":%zu,\"type\":\"VEC3\"},"
        "{\"bufferView\":2,\"componentType\":5125,\"count\":%zu,\"type\":\"SCALAR\"}],"
        "\"bufferViews\":["
        "{\"buffer\":0,\"byteOffset\":%zu,\"byteLength\":%zu,\"target\":34962},"
        "{\"buffer\":0,\"byteOffset\":%zu,\"byteLength\":%zu,\"target\":34962},"
        "{\"buffer\":0,\"byteOffset\":%zu,\"byteLength\":%zu,\"target\":34963}],"
        "\"buffers\":[{\"byteLength\":%zu}]}",
        positions.size() / 3,
        pmin[0], pmin[1], pmin[2], pmax[0], pmax[1], pmax[2],
        colors.size() / 3,
        indices.size(),
        posOff, posBytes,
        colOff, colBytes,
        idxOff, idxBytes,
        bin.size());

    std::string jsonStr(json);
    while (jsonStr.size() % 4 != 0) jsonStr.push_back(' ');
    while (bin.size() % 4 != 0) bin.push_back(0);

    const uint32_t jsonLen = static_cast<uint32_t>(jsonStr.size());
    const uint32_t binLen  = static_cast<uint32_t>(bin.size());
    const uint32_t totalLen = 12 + 8 + jsonLen + 8 + binLen;

    std::ofstream ofs(path, std::ios::binary);
    if (!ofs) { err = "cannot open " + path; return false; }

    uint32_t header[3] = {0x46546C67u, 2u, totalLen};   // "glTF", version 2
    ofs.write(reinterpret_cast<const char*>(header), sizeof(header));

    uint32_t chunkJson[2] = {jsonLen, 0x4E4F534Au};     // "JSON"
    ofs.write(reinterpret_cast<const char*>(chunkJson), sizeof(chunkJson));
    ofs.write(jsonStr.data(), jsonStr.size());

    uint32_t chunkBin[2] = {binLen, 0x004E4942u};       // "BIN\0"
    ofs.write(reinterpret_cast<const char*>(chunkBin), sizeof(chunkBin));
    ofs.write(reinterpret_cast<const char*>(bin.data()), bin.size());

    if (!ofs.good()) { err = "write failed"; return false; }
    return true;
}

} // namespace rk
