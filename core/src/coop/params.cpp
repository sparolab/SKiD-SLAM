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

std::string slurp(const std::string& path)
{
    std::ifstream f(path);
    if (!f) throw std::runtime_error("coop: cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

double match(const std::string& text, const std::string& rx, const std::string& what)
{
    std::smatch m;
    if (!std::regex_search(text, m, std::regex(rx))) throw std::runtime_error("coop: " + what + " not found");
    return std::stod(m[1].str());
}

// the tbai default of a robot.launch slope argument: optenv('SKID_ART_SLOPE_<NAME>', '<value>' if ...
double launchDefault(const std::string& launch, const std::string& env)
{
    return match(launch, "optenv\\('" + env + "',\\s*'([0-9.]+)'", env + " default in robot.launch");
}

// "key: value" under the first "<block>:" of a yaml file (indentation only)
double yamlValue(const std::string& path, const std::string& block, const std::string& key)
{
    std::ifstream f(path);
    if (!f) throw std::runtime_error("coop: cannot open " + path);
    bool in = block.empty();
    int bi = -1;
    for (std::string l; std::getline(f, l);) {
        std::string c = stripComment(l), t = trim(c);
        if (t.empty()) continue;
        if (!in) {
            if (t == block + ":") { in = true; bi = indent(c); }
            continue;
        }
        if (bi >= 0 && indent(c) <= bi) break;
        if (t.rfind(key + ":", 0) == 0) {
            std::string v = trim(t.substr(key.size() + 1));
            return v.rfind("rad(", 0) == 0 ? radExprToDeg(v) : std::stod(v);
        }
    }
    throw std::runtime_error("coop: " + (block.empty() ? "" : block + ".") + key + " not in " + path);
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
    const auto sl = path.find_last_of('/');
    const std::string dir = sl == std::string::npos ? std::string(".") : path.substr(0, sl);
    auto rel = [&](const std::string& k) {
        std::string p = need(k);
        return (!p.empty() && p[0] == '/') ? p : dir + "/" + p;
    };
    RobotConfig c;
    c.platform = need("platform");
    c.body.air = boolean("air");
    const std::string pc = rel("planner_config");
    if (!c.body.air) {
        c.body.step_m = std::stod(need("step_m"));
        c.body.half_width_m = std::stod(need("half_width_m"));
        const std::string sl = need("slope");
        if (sl == "edge") {
            c.body.slope = Body::Slope::kEdge;
            c.body.along_deg = yamlValue(pc, "PlanningParams", "max_inclination");
            c.body.across_deg = 90.0;
            const std::string vb = pc.substr(0, pc.find_last_of('/')) + "/voxblox_config.yaml";
            c.body.edge_spacing_m = 2.0 * yamlValue(vb, "", "tsdf_voxel_size");
        } else if (sl == "plane") {
            c.body.slope = Body::Slope::kPlane;
            const std::string L = slurp(rel("art_launch"));
            c.body.along_deg = launchDefault(L, "SKID_ART_SLOPE_ALONG_DEG");
            c.body.across_deg = launchDefault(L, "SKID_ART_SLOPE_CROSS_DEG");
            c.body.start_free_max_deg = launchDefault(L, "SKID_ART_SLOPE_START_FREE_MAX_DEG");
            c.fit.radius_m = launchDefault(L, "SKID_ART_SLOPE_FIT_RADIUS_M");
            const std::string ap = rel("art_planner");
            c.body.start_free_m = yamlValue(ap, "slope", "start_free_m");
            c.fit.min_radius_m = (yamlValue(ap, "torso", "length") + yamlValue(ap, "torso", "width")) * 0.25;
            c.fit.off_plane_m = match(slurp(rel("art_patch")), "fit_object_m\\{([0-9.]+)\\}", "fit_object_m in art_planner.patch");
        } else {
            throw std::runtime_error("coop: slope must be plane or edge in " + path);
        }
    }
    c.limit_first_region = boolean("limit_first_region");
    c.sensor = readGbplannerSensor(pc);
    return c;
}

}  // namespace coop
}  // namespace skid_slam
