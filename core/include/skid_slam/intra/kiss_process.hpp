// A robot's own loops registered as between robots (SKID_INTRA_REGISTRATION=kiss): skid_kiss_register --dense as a child
// process: KISS-Matcher -> small_gicp, the share of points, GICP both ways. KISS-Matcher v1.0.2 leaks memory per call, so
// the child is replaced as soon as it holds more than max_mb; one that has not taken the clouds and answered
// within timeout_s is replaced too.
#pragma once

#include <string>
#include <sys/types.h>
#include <vector>

#include <Eigen/Geometry>

namespace skid_slam {
namespace intra {

struct JoinedCloud
{
    std::vector<Eigen::Vector3f> points;  // the first n_far: at least min_range from their sensor
    std::size_t n_far = 0;
};

struct KissResult
{
    bool answered = false;  // false: no child, or it did not answer
    bool accepted = false;  // share and two-way check passed
    double share = 0, error_forward = -1, error_backward = -1, closure_m = -1;
    Eigen::Isometry3d T_target_source = Eigen::Isometry3d::Identity();
};

class KissProcess
{
public:
    explicit KissProcess(const std::string& executable, double max_mb = 400, double timeout_s = 10);
    ~KissProcess();
    KissProcess(const KissProcess&) = delete;
    KissProcess& operator=(const KissProcess&) = delete;

    KissResult align(const JoinedCloud& target, const JoinedCloud& source);
    int replaced() const { return replaced_; }      // children ended, for memory or for no answer
    int unanswered() const { return unanswered_; }  // registrations without an answer: not the same as "no loop"
    double largestMb() const { return largest_mb_; }

private:
    bool start();
    void stop();
    double residentMb() const;

    std::string executable_;
    double max_mb_, timeout_s_, largest_mb_ = 0;
    int replaced_ = 0, unanswered_ = 0, in_ = -1, out_ = -1;
    pid_t pid_ = -1;
};

}  // namespace intra
}  // namespace skid_slam
