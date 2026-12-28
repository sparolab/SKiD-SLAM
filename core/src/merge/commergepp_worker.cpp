#include "skid_slam/merge/commergepp_worker.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

namespace skid_slam {
namespace merge {

namespace {
template <typename T>
void put(std::string& out, const T& v)
{
    out.append(reinterpret_cast<const char*>(&v), sizeof(T));
}
}  // namespace

std::string json(const Json::Value& v)
{
    Json::StreamWriterBuilder w;
    w["indentation"] = "";
    return Json::writeString(w, v);
}

CommergeppWorker::CommergeppWorker(const WorkerOptions& s, const std::vector<std::string>& order,
                                   const std::string& events_path)
    : order_(order), events_(events_path)
{
    int in[2], out[2];
    if (pipe(in) || pipe(out))
        throw std::runtime_error("pipe");
    pid_ = fork();
    if (pid_ < 0)
        throw std::runtime_error("fork");
    if (pid_ == 0) {
        dup2(in[0], 0);
        dup2(out[1], 1);
        close(in[0]); close(in[1]); close(out[0]); close(out[1]);
        setenv("PYTHONDONTWRITEBYTECODE", "1", 1);
        unsetenv("PYTHONPATH");
        unsetenv("PYTHONHOME");
        // the worker's own option names (commergepp_worker.py)
        setenv("SKID_COMMERGEPP_HOLD_REGIONS", s.hold.c_str(), 1);
        setenv("SKID_COMMERGEPP_GUIDED", s.guided ? "on" : "off", 1);
        setenv("SKID_COMMERGEPP_GUIDED_MAX_ERROR", std::to_string(s.guided_max_error).c_str(), 1);
        setenv("SKID_COMMERGEPP_GUIDED_REACH_M", std::to_string(s.guided_reach_m).c_str(), 1);
        setenv("SKID_COMMERGEPP_RSSI", s.rssi ? "on" : "off", 1);
        setenv("SKID_COMMERGEPP_RSSI_SIGMA_DB", std::to_string(s.rssi_sigma_db).c_str(), 1);
        setenv("SKID_COMMERGEPP_RSSI_REACH_M", std::to_string(s.rssi_reach_m).c_str(), 1);
        setenv("SKID_COMMERGEPP_RSSI_MARGIN_M", std::to_string(s.rssi_margin_m).c_str(), 1);
        setenv("SKID_COMMERGEPP_RSSI_FLOOR_DBM", std::to_string(s.rssi_floor_dbm).c_str(), 1);
        if (s.matcher != "inlier") {  // inlier: nothing set, the environment as before
            setenv("SKID_MATCHER", s.matcher.c_str(), 1);
            setenv("SKID_KISS_REGISTER", s.kiss_register.c_str(), 1);
        } else {
            unsetenv("SKID_MATCHER");
        }
        if (s.join_close)
            setenv("SKID_JOIN_CLOSE", "on", 1);
        else
            unsetenv("SKID_JOIN_CLOSE");
        if (s.crosses)
            setenv("SKIDPP_COMMERGEPP_CROSSES", "on", 1);
        std::vector<std::string> args{s.python, s.worker, s.config};
        args.insert(args.end(), order.begin(), order.end());
        std::vector<char*> argv;
        for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
        argv.push_back(nullptr);
        execv(s.python.c_str(), argv.data());
        perror("execv");
        _exit(127);
    }
    close(in[0]);
    close(out[1]);
    to_ = fdopen(in[1], "wb");
    from_ = fdopen(out[0], "r");
    if (!events_)
        throw std::runtime_error("cannot write " + events_path);
}

CommergeppWorker::~CommergeppWorker()
{
    if (to_) fclose(to_);
    if (from_) fclose(from_);
    if (pid_ > 0) {
        int status = 0;
        waitpid(pid_, &status, 0);
    }
}

int CommergeppWorker::index(const std::string& robot) const
{
    const auto it = std::find(order_.begin(), order_.end(), robot);
    if (it == order_.end())
        throw std::runtime_error("worker: unknown robot " + robot);
    return int(it - order_.begin());
}

void CommergeppWorker::keyframe(const std::string& robot, double stamp, const std::vector<std::uint8_t>& payload)
{
    std::string body;
    put(body, std::uint8_t(index(robot)));
    put(body, stamp);
    body.append(reinterpret_cast<const char*>(payload.data()), payload.size());
    record('K', body);
}

void CommergeppWorker::level(const std::string& robot, double stamp, double dbm, double level_1m,
                             const std::string& anchor)
{
    std::string body;
    put(body, std::uint8_t(index(robot)));
    put(body, stamp);
    put(body, dbm);
    put(body, level_1m);
    body += anchor;
    record('R', body);
}

void CommergeppWorker::arrival(const std::string& robot, double stamp, double dbm)
{
    std::string body;
    put(body, std::uint8_t(index(robot)));
    put(body, stamp);
    put(body, dbm);
    record('A', body);
}

void CommergeppWorker::mateLevel(const std::string& mate, double stamp, double dbm, double level_1m)
{
    std::string body;
    put(body, std::uint8_t(index(mate)));
    put(body, stamp);
    put(body, dbm);
    put(body, level_1m);
    record('L', body);
}

void CommergeppWorker::solid(const std::string& robot, std::uint64_t keyframe, const std::vector<float>& rsolid)
{
    std::string body;
    put(body, std::uint8_t(index(robot)));
    put(body, keyframe);
    for (float v : rsolid) put(body, v);
    record('D', body);
}

void CommergeppWorker::proximity(const std::string& mate, double stamp, std::uint32_t n)
{
    std::string body;
    put(body, std::uint8_t(index(mate)));
    put(body, stamp);
    put(body, n);
    record('M', body);
}

void CommergeppWorker::scan(const std::string& robot, std::uint64_t keyframe, const std::vector<Eigen::Vector3f>* points)
{
    std::string body;
    put(body, std::uint8_t(index(robot)));
    put(body, keyframe);
    put(body, points ? std::uint32_t(points->size()) : std::uint32_t(0xFFFFFFFF));
    if (points)
        for (const auto& p : *points)
            for (int j = 0; j < 3; ++j) put(body, p(j));
    record('S', body);
}

void CommergeppWorker::finish() { record('F', ""); }

std::vector<Json::Value> CommergeppWorker::sync(double replay_time)
{
    record('P', "");
    fflush(to_);
    std::vector<Json::Value> events;
    char* line = nullptr;
    size_t cap = 0;
    Json::CharReaderBuilder b;
    while (getline(&line, &cap, from_) > 0) {
        Json::Value e;
        std::string err;
        std::istringstream is(line);
        if (!Json::parseFromStream(b, is, &e, &err))
            continue;
        const std::string ev = e["event"].asString();
        if (ev == "pong")
            break;
        e["replay_time"] = replay_time;
        events_ << json(e) << "\n";
        if (ev == "error")
            throw std::runtime_error("worker of " + order_[0] + ": " + e["reason"].asString());
        events.push_back(e);
    }
    free(line);
    events_.flush();
    return events;
}

void CommergeppWorker::note(Json::Value e, double replay_time)
{
    e["replay_time"] = replay_time;
    events_ << json(e) << "\n";
    events_.flush();
}

void CommergeppWorker::record(char kind, const std::string& body)
{
    const std::uint32_t n = body.size();
    if (fwrite(&kind, 1, 1, to_) != 1 || fwrite(&n, 4, 1, to_) != 1 || (n && fwrite(body.data(), 1, n, to_) != n))
        throw std::runtime_error("worker of " + order_[0] + " left");
}

}  // namespace merge
}  // namespace skid_slam
