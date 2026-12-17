#include "skid_slam/replay/kfdump.hpp"

#include <fstream>
#include <stdexcept>

namespace skid_slam {
namespace replay {

namespace {

constexpr std::uint32_t kMagic = 0x3144464B;  // "KFD1"

template <typename T>
bool get(std::istream& in, T& v)
{
    in.read(reinterpret_cast<char*>(&v), sizeof(T));
    return bool(in);
}

bool getMatrix(std::istream& in, Eigen::Matrix4d& M)
{
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (!get(in, M(i, j)))
                return false;
    return true;
}

template <typename T>
void put(std::ostream& out, const T& v)
{
    out.write(reinterpret_cast<const char*>(&v), sizeof(T));
}

}  // namespace

KfdumpFile readKfdump(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("kfdump: cannot open " + path);
    KfdumpFile file;
    while (true) {
        std::uint32_t magic = 0;
        if (!get(in, magic))
            break;  // clean end
        if (magic != kMagic)
            throw std::runtime_error("kfdump: bad magic in " + path + " after record "
                                     + std::to_string(file.records.size()));
        KfdumpRecord r;
        std::uint32_t K = 0, N = 0;
        bool ok = get(in, r.id) && get(in, r.stamp) && get(in, r.epoch) && getMatrix(in, r.T_local_sensor)
                  && getMatrix(in, r.inlier.T_ground) && get(in, K);
        if (ok) {
            r.inlier.tokens.resize(K);
            in.read(reinterpret_cast<char*>(r.inlier.tokens.data()), 8 * std::streamsize(K));
            ok = bool(in);
        }
        if (ok) {
            r.inlier.keypoints.resize(K, 3);
            for (std::uint32_t i = 0; ok && i < K; ++i)
                for (int j = 0; ok && j < 3; ++j)
                    ok = get(in, r.inlier.keypoints(i, j));
        }
        ok = ok && get(in, N);
        if (ok) {
            r.points.resize(N);
            for (std::uint32_t i = 0; ok && i < N; ++i)
                ok = get(in, r.points[i].x()) && get(in, r.points[i].y()) && get(in, r.points[i].z());
        }
        if (!ok) {
            file.truncated = true;
            break;
        }
        file.records.push_back(std::move(r));
    }
    return file;
}

void writeKfdump(const std::string& path, const std::vector<KfdumpRecord>& records)
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out)
        throw std::runtime_error("kfdump: cannot write " + path);
    for (const auto& r : records) {
        if (r.inlier.keypoints.rows() != (long)r.inlier.tokens.size())
            throw std::invalid_argument("kfdump: keypoints and tokens differ in number");
        put(out, kMagic);
        put(out, r.id);
        put(out, r.stamp);
        put(out, r.epoch);
        for (const Eigen::Matrix4d* M : {&r.T_local_sensor, &r.inlier.T_ground})
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    put(out, (*M)(i, j));
        put(out, (std::uint32_t)r.inlier.tokens.size());
        out.write(reinterpret_cast<const char*>(r.inlier.tokens.data()), 8 * std::streamsize(r.inlier.tokens.size()));
        for (long i = 0; i < r.inlier.keypoints.rows(); ++i)
            for (int j = 0; j < 3; ++j)
                put(out, r.inlier.keypoints(i, j));
        put(out, (std::uint32_t)r.points.size());
        for (const auto& p : r.points)
            for (int j = 0; j < 3; ++j)
                put(out, p(j));
    }
}

}  // namespace replay
}  // namespace skid_slam
