// Config readers of the cooperative exploration (no YAML library: the files are flat or read line by line).
#include "skid_slam/coop/params.hpp"

#include <cmath>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace skid_slam {
namespace coop {

namespace {

std::string trim(const std::string& s)
{
    auto a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    auto b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

std::string stripComment(const std::string& s)
{
    auto h = s.find('#');
    return h == std::string::npos ? s : s.substr(0, h);
}

int indent(const std::string& s) { return int(s.find_first_not_of(' ')); }

// "rad(2*pi)", "rad(2.0*pi)", "rad(70.4*pi/180)", "rad(90*pi/180)" -> degrees; a plain number is taken as radians
double radExprToDeg(std::string e)
{
    e = trim(e);
    static const std::regex rx(R"(rad\(\s*([0-9.]+)\s*\*\s*pi\s*(/\s*([0-9.]+))?\s*\))");
    std::smatch m;
    if (std::regex_match(e, m, rx)) {
        double a = std::stod(m[1].str());
        double rad = a * M_PI / (m[3].matched ? std::stod(m[3].str()) : 1.0);
        return rad * 180.0 / M_PI;
    }
    return std::stod(e) * 180.0 / M_PI;
}

}  // namespace

SensorModel readGbplannerSensor(const std::string& path)
{
    std::ifstream f(path);
    if (!f) throw std::runtime_error("coop: cannot open " + path);
    std::vector<std::string> lines;
    for (std::string l; std::getline(f, l);) lines.push_back(stripComment(l));
    // SensorParams: sensor_list: [NAME, ...]
    std::size_t i = 0;
    for (; i < lines.size(); ++i)
        if (trim(lines[i]) == "SensorParams:") break;
    if (i == lines.size()) throw std::runtime_error("coop: no SensorParams in " + path);
    const int base = indent(lines[i]);
    std::string name;
    std::size_t j = i + 1;
    for (; j < lines.size(); ++j) {
        if (trim(lines[j]).empty()) continue;
        if (indent(lines[j]) <= base) break;
        std::string t = trim(lines[j]);
        if (t.rfind("sensor_list:", 0) == 0) {
            auto a = t.find('['), b = t.find_first_of(",]", a + 1);
            if (a == std::string::npos || b == std::string::npos) break;
            name = trim(t.substr(a + 1, b - a - 1));
            if (name.size() >= 2 && (name.front() == '"' || name.front() == '\'')) name = name.substr(1, name.size() - 2);
        }
    }
    if (name.empty()) throw std::runtime_error("coop: no sensor_list in " + path);
    for (std::size_t k = i + 1; k < j; ++k) {
        if (trim(lines[k]) != name + ":") continue;
        const int ind = indent(lines[k]);
        SensorModel s;
        bool fov = false, range = false;
        for (std::size_t q = k + 1; q < j; ++q) {
            if (trim(lines[q]).empty()) continue;
            if (indent(lines[q]) <= ind) break;
            std::string t = trim(lines[q]);
            if (t.rfind("max_range:", 0) == 0) { s.range_m = std::stod(trim(t.substr(10))); range = true; }
            if (t.rfind("fov:", 0) == 0) {
                auto a = t.find('['), b = t.rfind(']');
                std::string in = t.substr(a + 1, b - a - 1);
                // split at the comma outside parentheses
                int depth = 0;
                std::size_t cut = std::string::npos;
                for (std::size_t z = 0; z < in.size(); ++z) {
                    if (in[z] == '(') ++depth;
                    if (in[z] == ')') --depth;
                    if (in[z] == ',' && depth == 0) { cut = z; break; }
                }
                if (cut == std::string::npos) throw std::runtime_error("coop: bad fov in " + path);
                s.h_fov_deg = radExprToDeg(in.substr(0, cut));
                s.v_fov_deg = radExprToDeg(in.substr(cut + 1));
                fov = true;
            }
        }
        if (!fov || !range) throw std::runtime_error("coop: sensor " + name + " lacks fov or max_range in " + path);
        return s;
    }
    throw std::runtime_error("coop: sensor " + name + " not defined in " + path);
}

RobotConfig readRobotConfig(const std::string& path)
{
    std::ifstream f(path);
    if (!f) throw std::runtime_error("coop: cannot open " + path);
    std::map<std::string, std::string> kv;
    for (std::string l; std::getline(f, l);) {
        l = trim(stripComment(l));
        if (l.empty()) continue;
        auto c = l.find(':');
        if (c == std::string::npos) throw std::runtime_error("coop: bad line '" + l + "' in " + path);
        kv[trim(l.substr(0, c))] = trim(l.substr(c + 1));
    }
    auto need = [&](const std::string& k) {
        auto it = kv.find(k);
        if (it == kv.end()) throw std::runtime_error("coop: " + k + " missing in " + path);
        return it->second;
    };
    auto boolean = [&](const std::string& k) {
        auto it = kv.find(k);
        return it != kv.end() && (it->second == "true" || it->second == "True" || it->second == "1");
    };
    RobotConfig c;
    c.platform = need("platform");
    c.body.air = boolean("air");
    if (!c.body.air) {
        c.body.step_m = std::stod(need("step_m"));
        c.body.along_deg = std::stod(need("along_deg"));
        c.body.across_deg = std::stod(need("across_deg"));
        c.body.half_width_m = std::stod(need("half_width_m"));
    }
    c.limit_first_region = boolean("limit_first_region");
    std::string pc = need("planner_config");
    if (!pc.empty() && pc[0] != '/') {
        auto s = path.find_last_of('/');
        pc = (s == std::string::npos ? std::string(".") : path.substr(0, s)) + "/" + pc;
    }
    c.sensor = readGbplannerSensor(pc);
    return c;
}

}  // namespace coop
}  // namespace skid_slam
