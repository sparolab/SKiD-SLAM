#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cstdint>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace skid_coop {

// An accepted map relation is the event that matters. The arrival/guidance signal closes the
// current meeting episode so optimization updates cannot retrigger CBBA in that same episode.
class MeetingCoordinator
{
public:
    struct Event { std::string name, mate, revision; double stamp = 0; };

    explicit MeetingCoordinator(std::string self = {}) : self_(std::move(self)) {}

    void proximity(bool near, const std::string& mate)
    {
        const bool was_near = !near_sources_.empty();
        if (near) {
            near_sources_.insert(mate.empty() ? std::string{"unknown"} : mate);
            if (!was_near) episode_armed_ = true;
        } else {
            near_sources_.erase(mate.empty() ? std::string{"unknown"} : mate);
        }
    }

    void mapState(std::uint64_t accepted, const std::vector<std::string>& aligned, const std::string& state_token,
                  const Eigen::Vector3d& self_pos, double now)
    {
        std::set<std::string> robots(aligned.begin(), aligned.end());
        if (accepted == 0 || self_.empty() || !robots.count(self_) || robots.size() < 2) return;
        std::string mate;
        for (const auto& r : robots) if (r != self_) { mate = r; break; }
        std::ostringstream s;
        s << accepted << "|" << state_token;
        const std::string revision = s.str();
        std::ostringstream topology_stream;
        for (const auto& r : robots) topology_stream << r << ";";
        const std::string topology = topology_stream.str();
        // Pose-graph settling can publish many different transforms for one
        // topology. Same-topology updates are accepted again only after a new
        // proximity episode and real motion away from the previous fusion.
        // A newly aligned robot is a new relation directly.
        if (fused_ && topology == last_topology_) {
            if (!episode_armed_ || !fusion_pos_valid_ ||
                (self_pos - fusion_pos_).head<2>().norm() < kEpisodeSeparationM)
                return;
        }
        if (revision == last_revision_) return;
        last_revision_ = revision;
        last_topology_ = topology;
        fused_ = true;
        episode_armed_ = false;
        fusion_pos_ = self_pos;
        fusion_pos_valid_ = true;
        events_.push_back({"map_state", mate, revision, now});
        events_.push_back({"fusion_complete", mate, revision, now});
    }

    std::vector<Event> takeEvents() { std::vector<Event> out; out.swap(events_); return out; }

private:
    static constexpr double kEpisodeSeparationM = 8.0;
    bool fused_ = false, episode_armed_ = false;
    bool fusion_pos_valid_ = false;
    std::set<std::string> near_sources_;
    std::string self_, last_revision_, last_topology_;
    Eigen::Vector3d fusion_pos_ = Eigen::Vector3d::Zero();
    std::vector<Event> events_;
};

}  // namespace skid_coop
