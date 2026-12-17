// The terrain layer a robot shares with its teammates. See terrain.hpp.
#include "skid_slam/coop/terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>

#include <Eigen/Dense>
#include <limits>
#include <stdexcept>

namespace skid_slam {
namespace coop {

namespace {
constexpr std::size_t kMaxSamples = 400;  // per 0.2 m cell; beyond it every second sample is dropped
std::int64_t fkey(int ix, int iy) { return cellKey(ix, iy); }
int fdiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
float q01(float v) { return std::round(v * 100.f) / 100.f; }
}  // namespace

void TerrainLayer::addScan(const std::vector<Eigen::Vector3f>& pts, const Eigen::Vector3d& sensor,
                           const std::vector<Eigen::Vector2d>& robots_xy)
{
    const double f = P_.terrain_cell_m, R2 = P_.terrain_radius_m * P_.terrain_radius_m,
                 B2 = P_.body_clear_m * P_.body_clear_m;
    for (const auto& q : pts) {
        Eigen::Vector3d p = q.cast<double>();
        if ((p - sensor).squaredNorm() >= R2) continue;
        bool body = false;
        for (const auto& r : robots_xy)
            if ((p.head<2>() - r).squaredNorm() <= B2) { body = true; break; }
        if (body) continue;
        const int ix = int(std::floor(p.x() / f)), iy = int(std::floor(p.y() / f));
        auto& v = z_[fkey(ix, iy)];
        v.push_back(float(p.z()));
        if (v.size() > kMaxSamples) {
            std::size_t n = 0;
            for (std::size_t j = 0; j < v.size(); j += 2) v[n++] = v[j];
            v.resize(n);
        }
        for (int a = -1; a <= 1; ++a)  // the lowest ground within 3 x 3 reaches the neighbours
            for (int b = -1; b <= 1; ++b) dirty_.insert(cellKey(fdiv(ix + a, 2), fdiv(iy + b, 2)));
    }
}

TerrainCells TerrainLayer::update()
{
    TerrainCells out;
    std::unordered_map<std::int64_t, float> gcache;
    auto ground = [&](int ix, int iy) {  // 10th percentile of a 0.2 m cell, +inf if none
        const std::int64_t k = fkey(ix, iy);
        auto c = gcache.find(k);
        if (c != gcache.end()) return c->second;
        float g = std::numeric_limits<float>::infinity();
        auto it = z_.find(k);
        if (it != z_.end() && !it->second.empty()) {
            std::vector<float> v = it->second;
            std::size_t n = std::min(v.size() / 10, v.size() - 1);
            std::nth_element(v.begin(), v.begin() + n, v.end());
            g = v[n];
        }
        gcache[k] = g;
        return g;
    };
    for (CellKey ck : dirty_) {
        const int cx = cellX(ck), cy = cellY(ck);
        std::vector<float> gs;
        float step = 0;
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                const int ix = 2 * cx + a, iy = 2 * cy + b;
                const float g = ground(ix, iy);
                if (!std::isfinite(g)) continue;
                gs.push_back(g);
                float gm = g;
                for (int u = -1; u <= 1; ++u)
                    for (int v = -1; v <= 1; ++v) gm = std::min(gm, ground(ix + u, iy + v));
                std::vector<float> rel;
                for (float z : z_[fkey(ix, iy)])
                    if (z - gm < 1.2f) rel.push_back(z - gm);
                const std::size_t N = rel.size(), k = std::max<std::size_t>(3, std::size_t(std::ceil(0.4 * N)));
                if (N >= k) {
                    std::nth_element(rel.begin(), rel.begin() + (k - 1), rel.end(), std::greater<float>());
                    step = std::max(step, rel[k - 1]);
                }
            }
        if (gs.empty()) continue;
        std::nth_element(gs.begin(), gs.begin() + gs.size() / 2, gs.end());
        TerrainCell c{q01(gs[gs.size() / 2]), q01(std::clamp(step, 0.f, 2.55f))};
        cells_[ck] = c;
        auto s = sent_.find(ck);
        // resend when the value differs by resend_m from the value last SENT (not the previous one): a slow drift
        // is sent once it adds up to resend_m
        if (s == sent_.end() || std::fabs(s->second.ground - c.ground) >= P_.terrain_resend_m - 1e-4f ||
            std::fabs(s->second.step - c.step) >= P_.terrain_resend_m - 1e-4f) {
            sent_[ck] = c;
            out[ck] = c;
        }
    }
    dirty_.clear();
    return out;
}

bool TerrainLayer::fineGround(int ix, int iy, float& z) const
{
    auto it = z_.find(fkey(ix, iy));
    if (it == z_.end() || it->second.empty()) return false;
    std::vector<float> v = it->second;
    std::size_t n = std::min(v.size() / 10, v.size() - 1);
    std::nth_element(v.begin(), v.begin() + n, v.end());
    z = v[n];
    return true;
}

bool planeSlope(const std::function<bool(int, int, float&)>& height, double res, int ci, int cj, double radius,
                double off_plane, double min_radius, double& gx, double& gy)
{
    float z0;
    if (!height(ci, cj, z0)) return false;
    const int k = std::max(1, int(radius / res + 1e-9));
    std::vector<std::pair<int, int>> off;
    for (int a = -k; a <= k; ++a)
        for (int b = -k; b <= k; ++b)
            if ((a * a + b * b) * res * res <= radius * radius + 1e-9) off.emplace_back(a, b);
    std::size_t n_fp = 0;
    const int km = int(min_radius / res + 1e-9);
    for (int a = -km; a <= km; ++a)
        for (int b = -km; b <= km; ++b)
            if ((a * a + b * b) * res * res <= min_radius * min_radius + 1e-9) ++n_fp;
    const std::size_t n_min = std::max<std::size_t>(4, std::min(n_fp, (off.size() + 1) / 2));
    std::vector<double> px, py, pz;
    for (const auto& o : off) {
        float z;
        if (!height(ci + o.first, cj + o.second, z)) continue;
        px.push_back(o.first * res);
        py.push_back(o.second * res);
        pz.push_back(z - z0);
    }
    for (int it = 0; it < 4; ++it) {
        if (px.size() < n_min) return false;
        Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
        Eigen::Vector3d r = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < px.size(); ++i) {
            Eigen::Vector3d f(px[i], py[i], 1);
            A += f * f.transpose();
            r += f * pz[i];
        }
        Eigen::Vector3d pl = A.ldlt().solve(r);
        gx = pl.x();
        gy = pl.y();
        if (off_plane <= 0 || it == 3) return true;
        std::size_t kept = 0;
        for (std::size_t i = 0; i < px.size(); ++i)
            if (std::fabs(pl.x() * px[i] + pl.y() * py[i] + pl.z() - pz[i]) <= off_plane) {
                px[kept] = px[i];
                py[kept] = py[i];
                pz[kept] = pz[i];
                ++kept;
            }
        if (kept == px.size()) return true;
        px.resize(kept);
        py.resize(kept);
        pz.resize(kept);
    }
    return true;
}

// ---- wire -------------------------------------------------------------------------------------------------------
namespace {
template <class T>
void put(std::vector<std::uint8_t>& b, T v)
{
    std::uint8_t r[sizeof(T)];
    std::memcpy(r, &v, sizeof(T));
    b.insert(b.end(), r, r + sizeof(T));
}
struct Reader
{
    const std::vector<std::uint8_t>& b;
    std::size_t o = 0;
    template <class T>
    T get()
    {
        if (o + sizeof(T) > b.size()) throw std::runtime_error("coop terrain: message cut");
        T v;
        std::memcpy(&v, b.data() + o, sizeof(T));
        o += sizeof(T);
        return v;
    }
};
constexpr std::uint32_t kMagic = 0x31525443;  // "CTR1"
}  // namespace

std::vector<std::uint8_t> encodeTerrain(const std::string& sender, double stamp, const TerrainCells& cells)
{
    std::map<std::pair<int, int>, std::vector<std::pair<int, TerrainCell>>> tiles;
    for (const auto& kv : cells) {
        const int x = cellX(kv.first), y = cellY(kv.first);
        const int tx = fdiv(x, 16), ty = fdiv(y, 16);
        tiles[{tx, ty}].push_back({(x - tx * 16) * 16 + (y - ty * 16), kv.second});
    }
    std::vector<std::uint8_t> b;
    put<std::uint32_t>(b, kMagic);
    if (sender.size() > 255) throw std::runtime_error("coop terrain: sender name too long");
    put<std::uint8_t>(b, std::uint8_t(sender.size()));
    b.insert(b.end(), sender.begin(), sender.end());
    put<double>(b, stamp);
    put<std::uint32_t>(b, std::uint32_t(tiles.size()));
    for (auto& t : tiles) {
        if (t.first.first < INT16_MIN || t.first.first > INT16_MAX || t.first.second < INT16_MIN || t.first.second > INT16_MAX)
            throw std::runtime_error("coop terrain: tile out of range");
        put<std::int16_t>(b, std::int16_t(t.first.first));
        put<std::int16_t>(b, std::int16_t(t.first.second));
        std::sort(t.second.begin(), t.second.end(), [](const auto& a, const auto& c) { return a.first < c.first; });
        std::uint8_t bits[32] = {0};
        for (const auto& c : t.second) bits[c.first / 8] |= std::uint8_t(1u << (c.first % 8));
        b.insert(b.end(), bits, bits + 32);
        for (const auto& c : t.second) {
            put<std::int16_t>(b, std::int16_t(std::clamp(std::lround(c.second.ground * 100.f), -32768l, 32767l)));
            put<std::uint8_t>(b, std::uint8_t(std::clamp(std::lround(c.second.step * 100.f), 0l, 255l)));
        }
    }
    return b;
}

TerrainCells decodeTerrain(const std::vector<std::uint8_t>& b, std::string* sender, double* stamp)
{
    Reader r{b};
    if (r.get<std::uint32_t>() != kMagic) throw std::runtime_error("coop terrain: bad magic");
    const std::size_t n = r.get<std::uint8_t>();
    if (r.o + n > b.size()) throw std::runtime_error("coop terrain: message cut");
    std::string s(b.begin() + r.o, b.begin() + r.o + n);
    r.o += n;
    const double t = r.get<double>();
    const std::uint32_t nt = r.get<std::uint32_t>();
    TerrainCells out;
    for (std::uint32_t k = 0; k < nt; ++k) {
        const int tx = r.get<std::int16_t>(), ty = r.get<std::int16_t>();
        if (r.o + 32 > b.size()) throw std::runtime_error("coop terrain: message cut");
        std::uint8_t bits[32];
        std::memcpy(bits, b.data() + r.o, 32);
        r.o += 32;
        for (int j = 0; j < 256; ++j) {
            if (!(bits[j / 8] & (1u << (j % 8)))) continue;
            TerrainCell c;
            c.ground = r.get<std::int16_t>() / 100.f;
            c.step = r.get<std::uint8_t>() / 100.f;
            out[cellKey(tx * 16 + j / 16, ty * 16 + j % 16)] = c;
        }
    }
    if (r.o != b.size()) throw std::runtime_error("coop terrain: trailing bytes");
    if (sender) *sender = s;
    if (stamp) *stamp = t;
    return out;
}

}  // namespace coop
}  // namespace skid_slam
