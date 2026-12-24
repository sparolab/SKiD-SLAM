// Byte encoding of the cooperative-exploration messages. See wire.hpp.
#include "skid_slam/coop/wire.hpp"

#include <cstring>
#include <stdexcept>

namespace skid_slam {
namespace coop {

namespace {
constexpr std::uint32_t kMagic = 0x31414243;  // "CBA1"
constexpr std::uint32_t kMeetMagic = 0x3154454d;  // "MET1"

struct W
{
    std::vector<std::uint8_t> b;
    template <class T>
    void put(T v)
    {
        std::uint8_t r[sizeof(T)];
        std::memcpy(r, &v, sizeof(T));
        b.insert(b.end(), r, r + sizeof(T));
    }
    void str(const std::string& s)
    {
        if (s.size() > 255) throw std::runtime_error("coop auction: string too long");
        put<std::uint8_t>(std::uint8_t(s.size()));
        b.insert(b.end(), s.begin(), s.end());
    }
};
struct R
{
    const std::vector<std::uint8_t>& b;
    std::size_t o = 0;
    template <class T>
    T get()
    {
        if (o + sizeof(T) > b.size()) throw std::runtime_error("coop auction: message cut");
        T v;
        std::memcpy(&v, b.data() + o, sizeof(T));
        o += sizeof(T);
        return v;
    }
    std::string str()
    {
        std::size_t n = get<std::uint8_t>();
        if (o + n > b.size()) throw std::runtime_error("coop auction: message cut");
        std::string s(b.begin() + o, b.begin() + o + n);
        o += n;
        return s;
    }
};
}  // namespace

std::vector<std::uint8_t> encodeAuction(const AuctionMsg& m)
{
    W w;
    w.put<std::uint32_t>(kMagic);
    w.str(m.sender);
    w.put<std::uint32_t>(m.round);
    w.put<double>(m.stamp);
    w.put<std::uint8_t>(m.body.air ? 1 : 0);
    w.put<float>(float(m.body.step_m));
    w.put<float>(float(m.body.along_deg));
    w.put<float>(float(m.body.across_deg));
    w.put<float>(float(m.body.half_width_m));
    w.put<std::uint16_t>(std::uint16_t(m.stamps.size()));
    for (const auto& kv : m.stamps) { w.str(kv.first); w.put<double>(kv.second); }
    w.put<std::uint16_t>(std::uint16_t(m.ads.size()));
    for (const auto& a : m.ads) {
        w.str(a.key);
        w.put<float>(float(a.centre.x()));
        w.put<float>(float(a.centre.y()));
        w.put<float>(float(a.gain_m3));
    }
    w.put<std::uint16_t>(std::uint16_t(m.bids.size()));
    for (const auto& e : m.bids) { w.str(e.key); w.put<double>(e.y); w.str(e.z); }
    w.put<std::uint8_t>(std::uint8_t(m.path.size()));
    for (const auto& k : m.path) w.str(k);
    return w.b;
}

AuctionMsg decodeAuction(const std::vector<std::uint8_t>& b)
{
    R r{b};
    if (r.get<std::uint32_t>() != kMagic) throw std::runtime_error("coop auction: bad magic");
    AuctionMsg m;
    m.sender = r.str();
    m.round = r.get<std::uint32_t>();
    m.stamp = r.get<double>();
    m.body.air = r.get<std::uint8_t>() != 0;
    m.body.step_m = r.get<float>();
    m.body.along_deg = r.get<float>();
    m.body.across_deg = r.get<float>();
    m.body.half_width_m = r.get<float>();
    for (int n = r.get<std::uint16_t>(); n > 0; --n) {
        std::string k = r.str();
        m.stamps[k] = r.get<double>();
    }
    for (int n = r.get<std::uint16_t>(); n > 0; --n) {
        RegionAd a;
        a.key = r.str();
        a.centre.x() = r.get<float>();
        a.centre.y() = r.get<float>();
        a.gain_m3 = r.get<float>();
        m.ads.push_back(a);
    }
    for (int n = r.get<std::uint16_t>(); n > 0; --n) {
        BidEntry e;
        e.key = r.str();
        e.y = r.get<double>();
        e.z = r.str();
        m.bids.push_back(e);
    }
    for (int n = r.get<std::uint8_t>(); n > 0; --n) m.path.push_back(r.str());
    if (r.o != b.size()) throw std::runtime_error("coop auction: trailing bytes");
    return m;
}

std::vector<std::uint8_t> encodeMeet(const MeetMsg& m)
{
    W w;
    w.put<std::uint32_t>(kMeetMagic);
    w.str(m.sender);
    w.put<std::uint32_t>(m.epoch);
    w.put<std::uint8_t>(m.kind);
    w.put<double>(m.stamp);
    w.str(m.frame);
    if (m.points.size() > 255 || m.way_m.size() > 255) throw std::runtime_error("coop meet: too many points");
    w.put<std::uint8_t>(std::uint8_t(m.points.size()));
    for (const auto& p : m.points) { w.put<double>(p.x()); w.put<double>(p.y()); w.put<double>(p.z()); }
    w.put<std::uint8_t>(std::uint8_t(m.way_m.size()));
    for (double v : m.way_m) w.put<double>(v);
    w.put<double>(m.speed);
    w.put<double>(m.t_meet);
    w.put<std::uint64_t>(m.hash);
    return w.b;
}

MeetMsg decodeMeet(const std::vector<std::uint8_t>& b)
{
    R r{b};
    if (r.get<std::uint32_t>() != kMeetMagic) throw std::runtime_error("coop meet: bad magic");
    MeetMsg m;
    m.sender = r.str();
    m.epoch = r.get<std::uint32_t>();
    m.kind = r.get<std::uint8_t>();
    if (m.kind < MeetMsg::kPropose || m.kind > MeetMsg::kApproachAnswer) throw std::runtime_error("coop meet: bad kind");
    m.stamp = r.get<double>();
    m.frame = r.str();
    for (int n = r.get<std::uint8_t>(); n > 0; --n) {
        const double x = r.get<double>(), y = r.get<double>(), z = r.get<double>();
        m.points.emplace_back(x, y, z);
    }
    for (int n = r.get<std::uint8_t>(); n > 0; --n) m.way_m.push_back(r.get<double>());
    m.speed = r.get<double>();
    m.t_meet = r.get<double>();
    m.hash = r.get<std::uint64_t>();
    if (r.o != b.size()) throw std::runtime_error("coop meet: trailing bytes");
    return m;
}

}  // namespace coop
}  // namespace skid_slam
