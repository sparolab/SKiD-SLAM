#include "skid_slam/merge/wire.hpp"

#include <cstring>
#include <stdexcept>

namespace skid_slam {
namespace merge {
namespace wire {

namespace {
using Bytes = std::vector<std::uint8_t>;

template <typename T>
void put(Bytes& out, const T& v)
{
    const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
    out.insert(out.end(), p, p + sizeof(T));
}
void putString(Bytes& out, const std::string& s)
{
    if (s.size() > 0xFFFF)
        throw std::runtime_error("wire: string too long");
    put(out, std::uint16_t(s.size()));
    out.insert(out.end(), s.begin(), s.end());
}
void putMatrix(Bytes& out, const Eigen::Matrix4d& M)
{
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) put(out, M(i, j));
}

class Reader
{
public:
    explicit Reader(const Bytes& b) : b_(b) {}
    template <typename T>
    T get()
    {
        need(sizeof(T));
        T v;
        std::memcpy(&v, b_.data() + at_, sizeof(T));
        at_ += sizeof(T);
        return v;
    }
    std::string string()
    {
        const auto n = get<std::uint16_t>();
        need(n);
        std::string s(reinterpret_cast<const char*>(b_.data() + at_), n);
        at_ += n;
        return s;
    }
    Eigen::Matrix4d matrix()
    {
        Eigen::Matrix4d M;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) M(i, j) = get<double>();
        return M;
    }
    Bytes bytes(std::size_t n)
    {
        need(n);
        Bytes out(b_.begin() + at_, b_.begin() + at_ + n);
        at_ += n;
        return out;
    }
    bool atEnd() const { return at_ == b_.size(); }
    void end() const
    {
        if (at_ != b_.size())
            throw std::runtime_error("wire: trailing bytes");
    }

private:
    void need(std::size_t n) const
    {
        if (at_ + n > b_.size())
            throw std::runtime_error("wire: message cut");
    }
    const Bytes& b_;
    std::size_t at_ = 0;
};

constexpr std::uint8_t kVersion = 1;
enum Kind : std::uint8_t { kKeyframe = 'K', kScanRequest = 'Q', kScanResponse = 'S', kTransform = 'T' };

Reader open(const Bytes& b, Kind kind)
{
    Reader r(b);
    if (r.get<std::uint8_t>() != kind || r.get<std::uint8_t>() != kVersion)
        throw std::runtime_error("wire: not this message kind or version");
    return r;
}
Bytes start(Kind kind)
{
    Bytes out;
    put(out, std::uint8_t(kind));
    put(out, kVersion);
    return out;
}
}  // namespace

Bytes encode(const KeyframeMsg& m)
{
    Bytes out = start(kKeyframe);
    putString(out, m.robot);
    put(out, m.id);
    put(out, m.stamp);
    put(out, m.level_dbm);
    putMatrix(out, m.T_local_sensor);
    putString(out, m.local_map_frame);
    put(out, std::uint32_t(m.payload.size()));
    out.insert(out.end(), m.payload.begin(), m.payload.end());
    if (m.arrival_dbm)  // optional (SKID_MEET_DIRECT): absent = no bytes
        put(out, *m.arrival_dbm);
    return out;
}

Bytes encode(const ScanRequestMsg& m)
{
    Bytes out = start(kScanRequest);
    put(out, m.keyframe);
    return out;
}

Bytes encode(const ScanResponseMsg& m)
{
    Bytes out = start(kScanResponse);
    put(out, m.keyframe);
    put(out, std::uint8_t(m.points ? 1 : 0));
    const std::uint32_t n = m.points ? m.points->size() : 0;
    put(out, n);
    if (m.points)
        for (const auto& p : *m.points)
            for (int j = 0; j < 3; ++j) put(out, p(j));
    return out;
}

Bytes encode(const TransformMsg& m)
{
    Bytes out = start(kTransform);
    putString(out, m.publisher);
    putString(out, m.child);
    const auto& p = m.T_child_publisher;
    for (double v : {double(p.x), double(p.y), double(p.z), double(p.roll), double(p.pitch), double(p.yaw)}) put(out, v);
    if (m.covariance)  // optional (robot_graph_noise marginal): upper triangle, row by row; absent = no bytes
        for (int i = 0; i < 6; ++i)
            for (int j = i; j < 6; ++j) put(out, (*m.covariance)(i, j));
    return out;
}

std::shared_ptr<KeyframeMsg> decodeKeyframe(const Bytes& b)
{
    Reader r = open(b, kKeyframe);
    auto m = std::make_shared<KeyframeMsg>();
    m->robot = r.string();
    m->id = r.get<std::uint64_t>();
    m->stamp = r.get<double>();
    m->level_dbm = r.get<double>();
    m->T_local_sensor = r.matrix();
    m->local_map_frame = r.string();
    m->payload = r.bytes(r.get<std::uint32_t>());
    if (!r.atEnd())
        m->arrival_dbm = r.get<double>();
    r.end();
    return m;
}

std::shared_ptr<ScanRequestMsg> decodeScanRequest(const Bytes& b)
{
    Reader r = open(b, kScanRequest);
    auto m = std::make_shared<ScanRequestMsg>();
    m->keyframe = r.get<std::uint64_t>();
    r.end();
    return m;
}

std::shared_ptr<ScanResponseMsg> decodeScanResponse(const Bytes& b)
{
    Reader r = open(b, kScanResponse);
    auto m = std::make_shared<ScanResponseMsg>();
    m->keyframe = r.get<std::uint64_t>();
    const bool there = r.get<std::uint8_t>() != 0;
    const auto n = r.get<std::uint32_t>();
    auto pts = std::make_shared<std::vector<Eigen::Vector3f>>();
    pts->reserve(n);
    for (std::uint32_t i = 0; i < n; ++i) {
        const float x = r.get<float>(), y = r.get<float>(), z = r.get<float>();
        pts->emplace_back(x, y, z);
    }
    r.end();
    m->owned = pts;
    m->points = there ? pts.get() : nullptr;
    return m;
}

std::shared_ptr<TransformMsg> decodeTransform(const Bytes& b)
{
    Reader r = open(b, kTransform);
    auto m = std::make_shared<TransformMsg>();
    m->publisher = r.string();
    m->child = r.string();
    auto& p = m->T_child_publisher;
    p.x = r.get<double>(); p.y = r.get<double>(); p.z = r.get<double>();
    p.roll = r.get<double>(); p.pitch = r.get<double>(); p.yaw = r.get<double>();
    if (!r.atEnd()) {
        Eigen::Matrix<double, 6, 6> c;
        for (int i = 0; i < 6; ++i)
            for (int j = i; j < 6; ++j) c(i, j) = c(j, i) = r.get<double>();
        m->covariance = c;
    }
    r.end();
    return m;
}

std::uint64_t payloadKeyframeId(const Bytes& payload)
{
    std::uint64_t value = 0;
    int shift = 0;
    for (std::size_t i = 0; i < payload.size() && i < 10; ++i) {
        value |= std::uint64_t(payload[i] & 0x7F) << shift;
        if (!(payload[i] & 0x80))
            return value;
        shift += 7;
    }
    throw std::runtime_error("wire: no keyframe id in the payload");
}

}  // namespace wire
}  // namespace merge
}  // namespace skid_slam
