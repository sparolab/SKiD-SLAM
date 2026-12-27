#include "skid_slam/intra/kiss_process.hpp"

#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <fstream>

#include <fcntl.h>
#include <poll.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

namespace skid_slam {
namespace intra {

namespace {
bool writeAll(int fd, const void* data, std::size_t n)
{
    const char* p = static_cast<const char*>(data);
    while (n > 0) {
        const ssize_t k = write(fd, p, n);
        if (k < 0 && errno == EINTR)
            continue;
        if (k <= 0)
            return false;
        p += k, n -= std::size_t(k);
    }
    return true;
}
}  // namespace

KissProcess::KissProcess(const std::string& executable, double max_mb, double timeout_s)
    : executable_(executable), max_mb_(max_mb), timeout_s_(timeout_s)
{
}

KissProcess::~KissProcess() { stop(); }

bool KissProcess::start()
{
    if (pid_ > 0)
        return true;
    if (access(executable_.c_str(), X_OK) != 0)
        return false;
    int to[2], from[2];
    if (pipe2(to, O_CLOEXEC) != 0)
        return false;
    if (pipe2(from, O_CLOEXEC) != 0) {
        close(to[0]), close(to[1]);
        return false;
    }
    const pid_t parent = getpid();
    const pid_t child = fork();
    if (child == 0) {
        prctl(PR_SET_PDEATHSIG, SIGKILL);
        if (getppid() != parent)
            _exit(1);
        dup2(to[0], 0);
        dup2(from[1], 1);
        execl(executable_.c_str(), executable_.c_str(), "--dense", static_cast<char*>(nullptr));
        _exit(127);
    }
    close(to[0]), close(from[1]);
    if (child < 0) {
        close(to[1]), close(from[0]);
        return false;
    }
    pid_ = child, in_ = to[1], out_ = from[0];
    std::signal(SIGPIPE, SIG_IGN);  // a dead child is a failed write, not the end of the node
    return true;
}

void KissProcess::stop()
{
    if (pid_ <= 0)
        return;
    close(in_), close(out_);
    kill(pid_, SIGKILL);
    waitpid(pid_, nullptr, 0);
    pid_ = -1;
}

double KissProcess::residentMb() const
{
    std::ifstream f("/proc/" + std::to_string(pid_) + "/statm");
    double total = 0, resident = 0;
    f >> total >> resident;
    return resident * double(sysconf(_SC_PAGESIZE)) / 1048576.0;
}

KissResult KissProcess::align(const JoinedCloud& target, const JoinedCloud& source)
{
    KissResult r;
    if (!start())
        return r;
    bool ok = true;
    for (const JoinedCloud* c : {&target, &source}) {
        const std::uint32_t n[2] = {std::uint32_t(c->points.size()), std::uint32_t(c->n_far)};
        static_assert(sizeof(Eigen::Vector3f) == 12, "points go out as they lie in memory");
        ok = ok && writeAll(in_, n, 8) && writeAll(in_, c->points.data(), 12 * c->points.size());
    }
    char buffer[1 + 20 * 8];
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s_);
    for (std::size_t have = 0; ok && have < sizeof(buffer);) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(end - std::chrono::steady_clock::now()).count();
        pollfd p{out_, POLLIN, 0};
        const int k = left > 0 ? poll(&p, 1, int(left)) : 0;
        if (k < 0 && errno == EINTR)
            continue;
        const ssize_t got = k > 0 ? read(out_, buffer + have, sizeof(buffer) - have) : 0;
        ok = got > 0;
        have += ok ? std::size_t(got) : 0;
    }
    if (!ok) {
        stop();
        ++replaced_;
        return r;
    }
    double v[20];
    std::memcpy(v, buffer + 1, sizeof(v));
    r.answered = true;
    r.accepted = buffer[0] != 0;
    r.share = v[0], r.error_forward = v[1], r.error_backward = v[2], r.closure_m = v[3];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) r.T_target_source.matrix()(i, j) = v[4 + 4 * i + j];
    const double mb = residentMb();
    largest_mb_ = std::max(largest_mb_, mb);
    if (mb > max_mb_) {
        stop();
        ++replaced_;
    }
    return r;
}

}  // namespace intra
}  // namespace skid_slam
