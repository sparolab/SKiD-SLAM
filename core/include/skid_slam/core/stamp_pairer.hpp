// Pairs each scan with the pose that carries the scan's own stamp, in whichever order the two arrive.
//
// solid_node publishes its pose only after it has received the scan, so the scan is usually here first. Taking the
// closest pose at that moment gives a 30 Hz scan the pose of the scan before (0.033 s old).
#pragma once

#include <cmath>
#include <cstddef>
#include <deque>
#include <utility>
#include <vector>

namespace skid_slam {

template <typename Scan, typename Pose>
class StampPairer
{
public:
    explicit StampPairer(double tolerance = 1e-3, size_t max_scans = 200, size_t max_poses = 400)
        : tolerance_(tolerance), max_scans_(max_scans), max_poses_(max_poses) {}

    // Both return the pairs that became complete, in the order of the scans.
    std::vector<std::pair<Scan, Pose>> addScan(double stamp, const Scan& scan)
    {
        scans_.emplace_back(stamp, scan);
        return match();
    }
    std::vector<std::pair<Scan, Pose>> addPose(double stamp, const Pose& pose)
    {
        poses_.emplace_back(stamp, pose);
        return match();
    }

    size_t dropped() const { return dropped_; }   // scans whose pose never came
    size_t waiting() const { return scans_.size(); }

private:
    std::vector<std::pair<Scan, Pose>> match()
    {
        std::vector<std::pair<Scan, Pose>> out;
        while (!scans_.empty()) {
            const double t = scans_.front().first;
            while (!poses_.empty() && poses_.front().first < t - tolerance_)
                poses_.pop_front();
            if (poses_.empty())
                break;                             // its pose may still come
            if (poses_.front().first <= t + tolerance_) {
                out.emplace_back(scans_.front().second, poses_.front().second);
                poses_.pop_front();
            } else {
                ++dropped_;                        // a later pose is here already: this scan's pose is missing
            }
            scans_.pop_front();
        }
        while (scans_.size() > max_scans_) { scans_.pop_front(); ++dropped_; }
        while (poses_.size() > max_poses_) poses_.pop_front();
        return out;
    }

    double tolerance_;
    size_t max_scans_, max_poses_, dropped_ = 0;
    std::deque<std::pair<double, Scan>> scans_;
    std::deque<std::pair<double, Pose>> poses_;
};

}  // namespace skid_slam
