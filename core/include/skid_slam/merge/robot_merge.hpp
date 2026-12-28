// One robot's distributed merge (ROS-free): its Commerge++ worker (own robot first) and the SKiD back end
// (MapFusion, matching symmetric) above it, with the glue between them moved unchanged from
// tools/replay/skid_replay.cpp. The offline replay and the ROS nodes both drive it; everything that goes to a
// teammate leaves through the Outbox, everything from a teammate comes in through receive().
//
// Per robot:
//   - the worker gets the robot's own keyframes and anchor levels, and what reached the robot over the link:
//     teammates' keyframes (InLiER++ PROTOCOL v1 payload + the anchor level the teammate measured) and, for guided
//     registration, the teammates' scans it asked for.
//   - backend on: a join of the worker that involves the robot (pairwise T) is its estimate of the teammate's frame
//     (addPairwiseEstimate); estimates are shared over the link (addRobotTransform) and the robot-frame graph
//     combines them; map_transform is the frame the robot publishes (fleet[0] anchors the frames).
//   - backend full (SKiD back end): every Commerge++ registration that involves the robot (cross event) goes to
//     SKiD's PCM (addInterRobotLoop) -> frame transform -> frame-transform graph; joins are logged, not used.
//     A cross between two joined robots waits for Commerge++'s verdict (cross_verdict, gate graph_chi2) and is
//     dropped when rejected (cross_dropped in fusion_<robot>.jsonl).
//   - backend off: no estimates are shared (each robot's frames come from its own worker's joins only).
// Outputs in out_dir: events_<robot>.jsonl, fusion_<robot>.jsonl, and with graph_log graph_<robot>.jsonl.
#pragma once

#include <json/json.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/core/map_fusion.hpp"
#include "skid_slam/link/link_model.hpp"
#include "skid_slam/merge/close_pair.hpp"
#include "skid_slam/merge/commergepp_worker.hpp"

namespace skid_slam {
namespace merge {

// ------------------------------------------------------------------------------------------------ messages
struct KeyframeMsg
{
    std::string robot;
    std::uint64_t id;
    double stamp;
    std::vector<std::uint8_t> payload;
    double level_dbm;
    Eigen::Matrix4d T_local_sensor = Eigen::Matrix4d::Identity();  // also in the payload; kept for the graph log
    std::string local_map_frame;  // the sender's local map frame name (ROS nodes; empty in the replay)
    // SKID_MEET_DIRECT: the level the sender's own arrival rule reads at the keyframe (a flying robot's at the
    // reference antenna height, rssi_aerial_arrival_level.py; a ground robot's as measured). Only the meeting
    // trigger uses it; absent (switch off) = no bytes on the wire.
    std::optional<double> arrival_dbm;
    // SKID_MATCHER=solid: the keyframe's R-SOLiD (solid::Config::num_range values); empty (inlier) = no bytes on the wire
    std::vector<float> solid;
};
struct ScanRequestMsg
{
    std::uint64_t keyframe;
};
struct ScanResponseMsg
{
    std::uint64_t keyframe;
    const std::vector<Eigen::Vector3f>* points;  // nullptr: not there
    std::shared_ptr<const std::vector<Eigen::Vector3f>> owned;  // optional storage behind points
};
struct TransformMsg
{
    std::string publisher, child;  // fusion names
    Pose6D T_child_publisher;
    // robot_graph_noise marginal: the estimate's covariance (Pose3 tangent, rotation first); none in constant
    std::optional<Eigen::Matrix<double, 6, 6>> covariance;
};

// Relayed, not read from a teammate's local ROS topic. Stamps use the fleet's shared clock.
// A sequence orders phase changes even when two messages have the same timestamp.
struct MeetStateMsg
{
    std::uint64_t epoch = 0, seq = 0;
    double stamp = 0;
    bool gather = false;
};
constexpr std::uint64_t kMeetStateBytes = 2 + 8 + 8 + 8 + 1;
constexpr double kMeetStateMaxAgeS = 5.0;
inline bool intraMeetingPeerAllowed(bool gather, std::uint64_t epoch, double since,
                                    const MeetStateMsg* peer, double now)
{
    return gather && peer && peer->gather && peer->epoch == epoch && std::isfinite(peer->stamp)
           && peer->stamp >= since && peer->stamp <= now && now - peer->stamp <= kMeetStateMaxAgeS;
}

// intra_natural (SKID_INTRA_NATURAL): the pair's natural-meeting episode. Each robot counts its own natural meetings
// (the coop node's fusion_complete: a new robot joined, or a new proximity episode + motion) and keeps the episode
// open for intra_natural_window_s; the two robots see the event at different times and number it differently, so the
// episode of a PAIR is (own count, teammate's count). A batch may go, and may be applied, when both episodes are open
// and fresh, and both counts are newer than those of the last batch of that direction: one batch per pair per episode.
struct NaturalPair { std::uint64_t own = 0, peer = 0; };
inline bool intraNaturalAllowed(bool open, std::uint64_t own_n, const MeetStateMsg* peer, double now,
                                const NaturalPair* last)
{
    return open && own_n > 0 && peer && peer->gather && peer->epoch > 0 && std::isfinite(peer->stamp)
           && peer->stamp <= now && now - peer->stamp <= kMeetStateMaxAgeS
           && (last == nullptr || (own_n > last->own && peer->epoch > last->peer));
}

// SKID_INTRA_LOOP: the owner's latest loop-corrected poses of keyframes it sent before (keyframe id -> T_local_sensor),
// one batch per teammate when the link to it is up; the teammate answers with an ack of the seq.
struct KfPoseBatchMsg
{
    std::string robot;  // owner of the keyframes
    std::uint64_t seq = 0;
    std::vector<std::pair<std::uint64_t, Eigen::Matrix4d>> poses;
    // Present in meeting mode. Embedded so independent topic delivery order cannot lose the sender's state.
    std::optional<MeetStateMsg> meeting;
};
struct KfPoseAckMsg
{
    std::uint64_t seq = 0;
};
inline std::uint64_t kfPoseBatchBytes(const KfPoseBatchMsg& m)
{
    return 2 + 2 + m.robot.size() + 8 + 4 + m.poses.size() * (8 + 6 * 8) + (m.meeting ? 25 : 0);
}
constexpr std::uint64_t kKfPoseAckBytes = 2 + 8;

// Per-meeting quota; the peer's relayed phase/epoch/freshness must ALSO pass intraMeetingPeerAllowed.
inline bool intraMeetingBatchAllowed(bool gather, std::uint64_t epoch, const std::uint64_t* sent_epoch, bool pending)
{
    return gather && pending && (sent_epoch == nullptr || *sent_epoch != epoch);
}

// The level a teammate's keyframe tells the waiting robots (skid/mate_anchor_level, rssi_planner_inlet's arrival
// message): the level the teammate's own arrival rule read when it was sent (SKID_MATE_ARRIVAL_LEVEL or
// SKID_MEET_DIRECT on: a flying robot's at the reference antenna height), else its measured level as before.
inline double mateArrivalLevel(const KeyframeMsg& k) { return k.arrival_dbm.value_or(k.level_dbm); }

// wire sizes as the replay counted them
inline std::uint64_t keyframeBytes(const KeyframeMsg& k, const std::string& anchor_id)
{
    return k.payload.size() + 9 + 25 + anchor_id.size() + (k.arrival_dbm ? 8 : 0) + 4 * k.solid.size();  // payload + robot index + stamp +
                                                                                 // an R record (+ the arrival level)
}
constexpr std::uint64_t kScanRequestBytes = 8 + 8 + 4;
inline std::uint64_t scanResponseBytes(const std::vector<Eigen::Vector3f>* pts)
{
    return 8 + 4 + 1 + (pts ? 12 * pts->size() : 0);
}
constexpr std::uint64_t kTransformBytes = 6 * 8 + 16;
constexpr std::uint64_t kTransformCovarianceBytes = 21 * 8;  // added when the covariance is sent

// ------------------------------------------------------------------------------------------------ pose helpers
Pose6D toPose6D(const Eigen::Matrix4d& T);
Eigen::Matrix4d toMatrix(const Pose6D& p);
Json::Value poseJson(const Pose6D& p);
Json::Value matrixJson(const Eigen::Matrix4d& M);

struct MergeOptions
{
    WorkerOptions worker;
    std::string out_dir;
    std::string anchor_id = "anchor_1";
    double level_1m = 0;          // anchor level at 1 m (dBm), with worker.rssi
    double scan_timeout_s = 15.0;  // a scan asked of a teammate and not answered by then is missing
    // SKID_SCAN_TIMEOUT_FIX: the requester waits scan_timeout_s + scan_answer_margin_s. The owner itself waits
    // scan_timeout_s for its own scan before it answers "unavailable", so with no margin (0 = the behaviour before)
    // that answer always came after the requester had given up and was dropped. See scanAnswerMargin().
    double scan_answer_margin_s = 0.0;
    bool backend = true;           // SKiD back end on (default; off = no transform messages)
    bool full = false;             // SKiD PCM over every registration (default off = joins as estimates)
    bool graph_log = false;        // graph_<robot>.jsonl (default off = no graph file, results alike)
    // full: standard deviations of a loop's rotation and translation in the frame-transform fit (default 0.01 rad and
    // 0.3 m; 0 = the behaviour before: variance 0.01 on all six components, so 1 rad weighed as 1 m)
    double loop_rot_sigma_rad = 0.01, loop_trans_sigma_m = 0.3;
    // full: MapFusionConfig::pcm_max_rotation_deg, on top of the unchanged PCM limit of 5.0 (0 = off, the behaviour
    // before). Two loops with a rotation sigma of 0.01 rad per axis agree within 3.3 deg in 99.9 % of the cases.
    double pcm_max_rotation_deg = 3.3;
    // MapFusionConfig::robot_graph_noise of the robot-frame graph: "constant" (default, the behaviour before: variance
    // 1 on every Between, every estimate so far) | "marginal" (latest estimate per pair and source with its covariance;
    // the covariance is sent with the shared estimate)
    std::string robot_graph_noise = "constant";
    // SKID_INTRA_LOOP: intra-robot loop closing (skid_intra_node) corrects this robot's keyframe poses; own keyframes
    // are sent with the latest correction, earlier ones are re-sent as a batch per teammate once the link to it is up
    // (a message from it arrived): at most one batch every intra_batch_period_s, one in flight per teammate, re-sent
    // (merged with newer poses) when not acked within intra_ack_timeout_s. Every pose batch, own or received, goes to
    // MapFusion::updateKeyframePoses once (PCM + frame fit again). Default off = the behaviour before.
    bool intra = false;
    double intra_batch_period_s = 5.0, intra_ack_timeout_s = 40.0;
    double intra_min_move_m = 0.01, intra_min_turn_rad = 0.002;  // a keyframe moved less than this is not re-sent
    // intra_at_meetings (default true): the pending poses go to a teammate as ONE batch per meeting, while this robot
    // and the teammate both report gather in the same epoch. Fresh relayed heartbeats gate sending; the receiver
    // checks again. Unacked poses are retained for the next meeting. false: whenever the link is up (a message
    // from the teammate), one batch in flight, re-sent when not acked within intra_ack_timeout_s.
    bool intra_at_meetings = true;
    // intra_natural (SKID_INTRA_NATURAL, default off; with intra_at_meetings): the meeting is the natural one
    // (naturalMeeting(), from the coop node's fusion_complete), not the scheduled gather: meetState() is ignored. An
    // accepted cross registration without a meeting opens nothing. The episode stays open intra_natural_window_s
    // (two robots of one run saw the same meeting 17 s apart).
    bool intra_natural = false;
    double intra_natural_window_s = 60.0;
    // meet_register (SKID_MEET_MATE_REGISTER, default off; with the coop node's SKID_MEET_MATE_PROXIMITY_M): at a
    // proximity meeting the node asks the worker for one meet_direct registration episode with the teammate
    // (proximityMeeting()). Nothing after the trigger changes: the worker's fit / dense / level / RSSI gates, its
    // pool and join rule or graph check, and the back end's PCM. Off: proximityMeeting() only reports "off".
    bool meet_register = false;
    // meet_before_join (SKID_MEET_BEFORE_JOIN, default off; needs the worker's direct registration module): a teammate
    // this robot is not joined with yet (pairDone()) and that is close by the radio level this robot measures of it (close_pair.hpp)
    // gets a registration episode every close_pair.retry_s, the same as a proximity meeting's. Nothing after the trigger changes. Off:
    // mateLevel() does nothing.
    bool meet_before_join = false;
    ClosePairOptions close_pair;
};

// The margin by which the requester outwaits the owner (SKID_SCAN_TIMEOUT_FIX): the request and the answer may each
// be held by the link for up to link_delay_s (the relay's new_topic_hold_s on the ideal link), and the owner checks
// its own timeouts once per tick_s (its 1 s timer), so its "unavailable" leaves up to one tick after scan_timeout_s.
inline double scanAnswerMargin(double link_delay_s, double owner_tick_s) { return 2.0 * link_delay_s + owner_tick_s; }
// When the requester counts an asked scan as missing.
inline double requesterScanTimeout(const MergeOptions& o) { return o.scan_timeout_s + o.scan_answer_margin_s; }

class RobotMerge
{
public:
    struct Outbox
    {
        std::function<void(const std::string& to, const std::string& type, std::uint64_t bytes, double t,
                           std::shared_ptr<const void> payload)> send;
        std::function<void(const std::string& type, std::uint64_t bytes, double t, std::shared_ptr<const void> payload)>
            broadcast;
    };
    // The robot's own scan of keyframe k, handed to done (nullptr: not there). done may be called at once (replay)
    // or later (ROS: after the keyframe node answered).
    using OwnScan = std::function<void(std::uint64_t k, std::function<void(const std::vector<Eigen::Vector3f>*)> done)>;

    // fleet: all robots in order (fleet[0] anchors the frames); id: this robot
    RobotMerge(const MergeOptions& o, const std::vector<std::string>& fleet, const std::string& id, Outbox outbox,
               OwnScan own_scan);
    ~RobotMerge();

    const std::string& id() const { return id_; }
    const std::string& fusionName() const { return fusion_name_; }
    std::string robotOfFusion(const std::string& fusion_name) const { return robot_of_fusion_.at(fusion_name); }

    // the robot's own keyframe at t with the anchor level it measured (and, SKID_MEET_DIRECT, the level its arrival
    // rule reads); it is also broadcast to the teammates
    void ownKeyframe(double t, std::uint64_t id, const Eigen::Matrix4d& T_local_sensor,
                     const std::vector<std::uint8_t>& payload, double level_dbm,
                     std::optional<double> arrival_dbm = std::nullopt, const std::vector<float>& solid = {});
    // SKID_INTRA_LOOP: the intra-robot loop closing's corrections (map <- odom) at its keyframe stamps, ascending
    // (all of them, after each accepted loop). Own keyframes are moved to correction(stamp) x raw pose; the moved ones
    // go to MapFusion at once and into every teammate's pending batch.
    void ownIntraCorrection(double t, const std::vector<std::pair<double, Eigen::Matrix4d>>& corrections);
    // SKID_INTRA_LOOP: this robot's meeting phase (coop meet: gather or not) and the meeting's epoch
    void meetState(bool gather, std::uint64_t epoch, double t);
    // intra_natural: this robot's natural meeting (the coop node's fusion_complete) opens its episode
    void naturalMeeting(double t);
    // meet_register: the coop node's proximity meeting n with `mate` -- the worker is asked for one registration
    // episode with it. Exactly one report per call reaches onMeetRegistered (at once when nothing can be tried,
    // else when the worker's episode closed, i.e. after its dense check): the worker's "meet_proximity" event plus
    // what the back end did with the episode's hypotheses (crosses, pcm_updated, frame_updates, the change of the
    // frame transform to the teammate in m / deg, seconds since the request). Also noted in the events file.
    void proximityMeeting(const std::string& mate, std::uint32_t n, double t);
    // meet_before_join: a level (dBm) this robot measured of a teammate's radio at `stamp`; may start one episode
    void mateLevel(const std::string& mate, double stamp, double dbm, double t);
    void onMeetRegistered(std::function<void(const Json::Value&)> f) { meet_registered_ = std::move(f); }
    // a message a teammate sent (keyframe, scan_request, scan_response, transform, kf_pose, kf_pose_ack, meet_state)
    // delivered at `at`
    void receive(const link::Message& m, double at);
    // scans asked of a teammate and not answered within scan_timeout_s: missing
    void timeouts(double t);
    // end of the run: the worker finishes, its last events are processed
    void finish(double t);

    // the robot-frame graph after the last optimization, in this robot's frame (empty before the first)
    const std::map<std::string, Eigen::Matrix4d>& frames() const { return frames_; }
    // local map frame names last received from each robot's keyframes (own: set by the caller)
    std::map<std::string, std::string> local_map_frames;
    // the number of robot-frame graph optimizations so far (changes whenever frames() may have)
    std::uint64_t frameUpdates() const { return frame_updates_; }

    // Scan health, per owner of the scans the worker asked for (this robot's own and each teammate's): asked, answered
    // with points, answered without (unavailable / empty), timed out, points; and the guided checks with their
    // assembled points. alarm: at least 3 scans asked and none came with points, or at least 1 guided check and
    // none had points on both sides. Also written to <out_dir>/scan_health_<robot>.json on every change.
    const Json::Value& scanHealth() const { return health_; }
    bool scanHealthAlarm() const;
    // One worker event: had a guided check points on both sides? Each check once: at its registration, or at the prior check that ended it.
    // Nothing for any other event ("checked" repeats a check, and its prior_check is null where none was made).
    static std::optional<bool> guidedPoints(const Json::Value& e);
    std::uint64_t scanHealthUpdates() const { return health_updates_; }

private:
    void sync(double t);
    void addCross(const Json::Value& e, double t);
    void dropHeldCross(const std::string& reason, double t);
    void graphNode(const std::string& owner, std::uint64_t k, double t);
    void graphLoops(const Json::Value& e, double t);
    void onFrameGraph(const MapFusion::FrameGraph& g);
    void scanAnswered(const std::string& owner, const std::vector<Eigen::Vector3f>* pts, bool timeout = false);
    void healthChanged();
    Eigen::Matrix4d correctionAt(double stamp) const;
    void applyPoses(const std::string& owner, const std::map<std::uint64_t, Eigen::Matrix4d>& poses, double t);
    void linkUp(const std::string& mate, double t);
    MeetStateMsg ownMeetMessage(double t);
    bool naturalOpen(double t) const { return nat_n_ > 0 && t <= nat_until_; }
    void publishMeetState(double t);
    void rememberPeerMeet(const std::string& mate, const MeetStateMsg& state, double t);
    void intraEvent(Json::Value v, double t);

    MergeOptions o_;
    std::vector<std::string> fleet_;
    std::string id_, fusion_name_;
    std::map<std::string, std::string> robot_of_fusion_, fusion_of_robot_;
    Outbox outbox_;
    OwnScan own_scan_;
    double now_ = 0;
    std::unique_ptr<CommergeppWorker> worker_;
    std::unique_ptr<MapFusion> fusion_;
    std::ofstream fusion_log_, graph_log_;
    std::map<std::pair<std::string, std::uint64_t>, Eigen::Matrix4d> local_pose_;  // keyframes held
    std::map<std::string, std::uint64_t> last_node_;  // owner -> last keyframe held (odometry edges)
    // graph log: held keyframes -> pose in this robot's frame last written (none before the first frames)
    std::map<std::pair<std::string, std::uint64_t>, std::optional<Eigen::Matrix4d>> node_map_;
    std::map<std::string, std::vector<int>> loop_cross_;  // full: teammate -> cross ids of its loops, in order
    // full: an after_join cross waiting for its cross_verdict (the worker's next event); only an accepted one is used
    std::optional<Json::Value> held_cross_;
    // meet_register: the open registration request per teammate (one at a time; a newer one replaces it)
    struct ProximityMeeting
    {
        std::uint32_t n = 0;
        double t0 = 0;
        bool had_frame = false, pcm_updated = false;
        Eigen::Matrix4d T0 = Eigen::Matrix4d::Identity();  // this robot's frame <- the teammate's, at the request
        std::uint64_t frame_updates0 = 0, crosses = 0;
    };
    std::map<std::string, ProximityMeeting> proximity_;
    std::function<void(const Json::Value&)> meet_registered_;
    // meet_before_join: its episodes are numbered from here on, apart from the coop node's meetings (no report to it)
    static constexpr std::uint32_t kBeforeJoin = 1u << 30;
    ClosePair close_pair_;
    std::uint32_t before_join_n_ = 0;
    // What this robot still has to do for a join with `mate`. MapFusion publishes a robot's frames only once it has
    // RECEIVED an estimate (gtsamFactorGraph runs with _global_odom_trans): a pair of which one side alone registered is
    // joined in the other side's map only. So a robot is done with a teammate when it has its own estimate of that pair
    // (sent to all), or when the teammate is in its map and somebody other than that teammate has sent an estimate.
    bool pairDone(const std::string& mate) const;
    std::set<std::string> own_estimates_, estimate_senders_;
    std::map<std::string, Eigen::Vector3d> newest_;  // robot -> position of its newest keyframe here, in its own map
    std::map<std::string, std::pair<Eigen::Vector3d, Eigen::Vector3d>> tried_at_;  // mate -> (own, its) at the last attempt
    void meetRegistered(const std::string& mate, Json::Value v, double t);
    Json::Value health_;
    std::uint64_t health_updates_ = 0;
    // guided registration: scans asked of teammates, (owner, keyframe) -> time asked
    std::map<std::pair<std::string, std::uint64_t>, double> asked_;
    std::map<std::string, Eigen::Matrix4d> frames_;
    bool collecting_own_scans_ = false;
    std::uint64_t frame_updates_ = 0;
    // SKID_INTRA_LOOP
    std::map<std::uint64_t, std::pair<double, Eigen::Matrix4d>> own_raw_;  // own keyframe -> (stamp, raw pose)
    std::vector<std::pair<double, Eigen::Matrix4d>> corrections_;          // (stamp, map <- odom), ascending
    std::map<std::string, std::map<std::uint64_t, Eigen::Matrix4d>> intra_pending_;  // mate -> poses not yet sent
    struct InFlight
    {
        std::uint64_t seq = 0;
        double sent = 0;
        std::map<std::uint64_t, Eigen::Matrix4d> poses;
    };
    std::map<std::string, InFlight> intra_inflight_;   // mate -> the batch sent and not yet acked
    std::map<std::string, double> intra_last_sent_;
    std::uint64_t intra_seq_ = 0;
    std::map<std::string, std::uint64_t> intra_applied_seq_;  // owner -> last batch applied
    std::map<std::pair<std::string, std::uint64_t>, Eigen::Matrix4d> intra_held_;  // batch poses of keyframes not yet here
    std::map<std::string, std::uint64_t> intra_sent_epoch_;  // mate -> meeting epoch of the last batch sent
    bool gather_ = false;
    std::uint64_t meet_epoch_ = 0;
    double gather_since_ = 0;
    std::uint64_t meet_seq_ = 0;
    std::optional<double> meet_last_sent_;
    std::map<std::string, MeetStateMsg> peer_meet_;
    // intra_natural
    std::uint64_t nat_n_ = 0;       // this robot's natural meetings so far
    double nat_until_ = -1e18;      // the episode is open until then
    bool nat_closed_ = true;        // its unacked batches went back to the pending poses
    std::map<std::string, NaturalPair> nat_sent_, nat_applied_;  // mate -> the pair episode of the last batch
};

}  // namespace merge
}  // namespace skid_slam
