#include "skid_slam/coop/bidlog.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace skid_slam {
namespace coop {
namespace {
std::string q(const std::string& s)
{
    std::string o = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        o += c;
    }
    return o + "\"";
}
std::string n(double v)
{
    if (!std::isfinite(v)) return "null";
    char b[64];
    std::snprintf(b, sizeof(b), "%.2f", v);
    return b;
}
std::string list(const std::vector<std::string>& v)
{
    std::string o = "[";
    for (std::size_t i = 0; i < v.size(); ++i) o += (i ? "," : "") + q(v[i]);
    return o + "]";
}
}  // namespace

std::string bidsJson(const Agent& a, const std::vector<double>& way_m, const std::vector<double>& gain_m3,
                     const std::function<double(int)>& value,
                     const std::vector<std::array<double, 2>>* centres)
{
    std::ostringstream s;
    s << "{\"round\":" << a.round() << ",\"pinned\":" << q(a.pinned()) << ",\"bundle\":" << list(a.bundle())
      << ",\"path\":" << list(a.path()) << ",\"regions\":[";
    const auto& keys = a.ownKeys();
    const auto& b = a.bundle();
    for (std::size_t i = 0; i < gain_m3.size(); ++i) {
        const std::string k = i < keys.size() ? keys[i] : std::string();
        const int pos = k.empty() ? -1 : int(std::find(b.begin(), b.end(), k) - b.begin());
        const bool bid_here = !k.empty() && a.ownRegionOf(k) == int(i);
        s << (i ? "," : "") << "{\"key\":" << q(k) << ",\"region\":" << i << ",\"gain_m3\":" << n(gain_m3[i])
          << ",\"way_m\":" << n(i < way_m.size() ? way_m[i] : NAN) << ",\"value\":" << n(value ? value(int(i)) : NAN)
          << ",\"centre\":";
        if (centres && i < centres->size())
            s << "[" << n((*centres)[i][0]) << "," << n((*centres)[i][1]) << "]";
        else
            s << "null";
        s
          << ",\"bid\":" << n(k.empty() ? NAN : a.bid(k)) << ",\"winner\":" << q(k.empty() ? "" : a.winner(k))
          << ",\"bid_on\":" << (bid_here ? "true" : "false")
          << ",\"bundle_pos\":" << (pos >= 0 && pos < int(b.size()) ? pos : -1) << "}";
    }
    s << "]}";
    return s.str();
}

}  // namespace coop
}  // namespace skid_slam
