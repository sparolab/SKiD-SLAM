// Cooperative exploration after the merge (ROS-free): fixed numbers, the robot's own abilities, config readers.
//
// Design: etc_ws/coauthor_manager/coop_feasibility_20261217/DESIGN.md (approved 2026-12-17). Every robot runs the
// same code on its own merged map: regions with the count-once rule (regions.hpp), bids from the robot's own LiDAR,
// terrain limits and achieved speed (bid.hpp), CBBA agreement over the link (cbba.hpp). Off by default; rule 2 is
// unchanged when it is off.
#pragma once

#include <Eigen/Core>
#include <vector>
#include <algorithm>

#include <string>

namespace skid_slam {
namespace coop {

// The design's fixed numbers (first guesses: keep them fixed, do not tune per scene; ask before changing) and the
// grid sizes of the offline feasibility test they were checked with.
// ART's terrain plane (exploration/patches/art_planner.patch, estimateSlope), the measure behind the ANYmal's slope
// limits: fitted by each robot on its own 0.2 m ground cells, sent per 0.4 m cell. radius_m 0: no gradient is fitted.
struct SlopeFit
{
    double radius_m = 0.0;        // robot.launch slope_fit_radius_m (tbai)
    double off_plane_m = 0.0;     // art_planner.patch fit_object_m: cells this far off the plane are refitted out
    double min_radius_m = 0.0;    // footprint radius (torso length + width) / 4 (art_planner.yaml): min-cell rule
};

struct Params
{
    // fixed by the design
    double match_radius_m = 15.0;      // regions matched between robots by position; also the split length
    double split_length_m = 15.0;      // a region longer than this along its main axis is split in two, repeatedly
    double near_region_m = 10.0;       // within this of the region: normal local planning (part C)
    double tau_s = 120.0;              // value = gain * exp(-arrival / tau)
    double first_limit_s = 120.0;      // a robot with limit_first_region: its first region within this
    double no_progress_s = 60.0;       // new round when the robot's region shows no progress this long (part C)
    double target_ahead_m = 15.0;      // part C: the planner's target, this far along the planned way to the region
    // part C option (a), default off: a new round's key for the same region (centre within match_radius_m of the
    // held one) continues the assignment; the no-progress timer keeps running across rounds, so a stuck robot still
    // loses it after no_progress_s. Off: every new key is a new assignment (its timer starts again).
    bool keep_while_progressing = false;
    // pin fix, default off (SKID_COOP_NO_EXHAUSTED_PIN): a busy robot is not pinned to an own region nearer a centre
    // it gave back as exhausted than its old target (2FQ3AA drone, 558.4 s). Only the pin skips it; bids are unchanged.
    bool no_exhausted_pin = false;
    // keep the target, default off (SKID_COOP_KEEP_TARGET; with release_on_arrival): a robot on its way to its region
    // (assigned_travel; the node reports the region with Agent::hold) keeps it through a round it did not start: it is
    // pinned to its own region nearest the held centre (within match_radius_m: keys change every round), and the pin
    // holds even when the first-region limit no longer admits that region (p3WO9U ANYmal, 342 s: its region moved from
    // 21 m to 24 m away, the pin was dropped and the target flipped twice). The pin's bid (kPin) beats any teammate's
    // bid on that region. Its own triggers (give-back, its own natural meeting) start a round in which it is not busy.
    bool keep_target = false;
    // SKID_COOP_FREE_LOCAL (with release_on_arrival, default off): a robot in free exploration that follows a round
    // it did not start bids only on regions within near_region_m of where it is, with a pinned bid (no teammate
    // wins inside that radius), and does not travel; everything farther is left to robots that will travel. The
    // claim ends with the round. A round it starts itself (its own meeting, stall, ...) is bid on as before.
    bool free_local = false;
    // fewer auctions, default 0 = off (SKID_COOP_AUCTION_MIN_GAP_S; with release_on_arrival): this robot starts no
    // auction within this time of the team's last round. A natural meeting's auction is held until then (not lost);
    // stall and frontier exhaustion fire once it has passed. Give-backs of a region are not delayed.
    double auction_min_gap_s = 0.0;
    // Five corrections found in recorded runs, each default off = the behaviour before:
    // SKID_COOP_GIVEBACK_ZONE: a region given back because the robot did not get there (past_predicted_arrival,
    // no_progress) is avoided by this robot like the other give-backs with a zone (max(unreachableRadius, match_radius_m)
    // for unreachable_block_s); without it 27 of 32 such give-backs were followed by the same place. With
    // release_on_arrival a robot that then gets no region for 2 x start_after_s explores freely (phase free_explore,
    // "no_region") instead of waiting for an assignment.
    bool giveback_zone = false;
    // SKID_COOP_MEETING_JOIN: a teammate's round that arrives while this robot's own meeting with that teammate is still
    // open is the meeting's one auction: this robot takes part fully and starts none of its own for it (coop_node).
    bool meeting_join = false;
    // SKID_COOP_TARGET_SPACING (with match_one_to_one): a robot does not hold a region within match_radius_m of one a
    // teammate holds under another key with a higher bid. One-to-one matching can leave two such keys when a third
    // robot has two regions there.
    bool target_spacing = false;
    // SKID_COOP_HEARD_ONLY: the agreement waits only for teammates heard within heard_within_s (and those not heard yet
    // at all, up to start_after_s). 3 heartbeats of 1 s: two lost messages in a row do not drop a teammate, and it is
    // less than start_after_s, the wait it shortens.
    bool heard_only = false;
    double heard_within_s = 3.0;
    // SKID_COOP_CONSUMED_SEEN: a region is not given back as "consumed" while none of its cells has been seen
    // (its centre moved in the new plan); the arrival deadline and no_progress still end it.
    bool consumed_seen = false;
    // SKID_COOP_REGION_FENCE: the test area as a simple polygon (dents allowed) in this robot's frame (simulator knowledge,
    // as the planners' SKID_SCENE_FENCE). Frontier outside it makes no region and unknown volume outside it is no gain, so
    // no robot is given a target it may not go to. Empty (default): the plan is unchanged.
    std::vector<Eigen::Vector2d> keep_in;
    // way-progress fix, default off (SKID_COOP_WAY_PROGRESS): before arrival (way > near_region_m) progress is the way
    // falling by a path cell below its last value; a longer replanned way becomes the new reference (timer not reset),
    // where off counts only a way below the best ever, so a replan that lengthens the way looks like no progress
    // (0V4GS3 robot2, robot3:2:6: way 15.3 -> 21.4 by replanning, then falling 21.4 -> 16.3 while driving; given back
    // at 60.2 s held, predicted arrival 81.2 s). Give back before arrival: no fall for no_progress_s, or not arrived
    // by the predicted arrival (way / speed at assignment) + no_progress_s. After arrival: the region's gain, unchanged.
    bool way_progress = false;
    // continue-deadline fix, default off (SKID_STEER_CONTINUE_DEADLINE): with way_progress, a "continued" region (same
    // region under a new round's key, keep_while_progressing) gets a new arrival deadline, now + way / speed +
    // no_progress_s with the way from where the robot is to the moved centre, as at assignment. Off: the deadline of
    // the first assignment is kept while "near" is cleared, so a robot that has arrived and is still harvesting gives
    // the region back as past_predicted_arrival (GY0ilI drone: 503.0, 663.6, 746.8 s; run 9 the same).
    bool continue_deadline = false;
    // continue-rekey fix, default off (SKID_COOP_CONTINUE_REKEY): a "continued" region (keep_while_progressing) keeps
    // the gain cells of its assignment under the new round's key (the node re-keys its held region; the new round's
    // cells are NOT added: a moving frontier would add cells every round and the region would never end), so the
    // seen part (seen_m3, kept >= 0) and the predicted gain it is measured against stay those of the assignment
    // (held gain = the assignment's agreed gain). Off: the node tracks the cells under the first key only, so after a
    // "continued" seen_m3 is -1, "done" is dead and only the planner's re-planned gain numbers feed the no-progress
    // timer (run 13 Cpx2cg drone: robot3:4:10 held 360-798 s across rounds 5-7, seen 449 of 5216 m3 at 543 s, -1
    // after; only go_to_P:deadline ended it). With the fix, once the robot has been near the region (since the
    // assignment, across "continued"), it is given back
    //   "low_remaining": held gain - seen < min_gain_m3;
    //   "stalled_near":  the seen part has not grown by a coop cell (cell_m^3) for no_progress_s (the planner's gain
    //                    number does not count);
    //   "cannot_finish": with planned meetings, the unseen rest / the seen rate over the last no_progress_s exceeds
    //                    the time left until the go-to-P deadline (t_meet - way to P / speed - meet_margin_s);
    // with the region's zone (centre, max(unreachableRadius(extent), match_radius_m): a re-planned region within
    // match_radius_m is the same region, as "continued" judges it) avoided by this robot for unreachable_block_s
    // (Agent::avoid, as "unreachable"), and the node starts a new round at once (reason = the give-back's).
    // Before the robot was near, "done" (agreed_region) is measured against the held gain too.
    bool continue_rekey = false;
    // unreachable give-back, default off (SKID_COOP_UNREACHABLE_GIVEBACK): the steer gives the held region back as
    // "unreachable" when, with the robot within R of the region's centre, unreachable_k ART goals became UNREACHABLE
    // (the adapter's planner_adapter/status; reasons of the planner itself not counted) or the exploration planner has
    // had no path for more than unreachable_no_path_s (gbplanner_status false); the robot then bids on no own region
    // whose centre lies within R of that centre for unreachable_block_s (Agent::avoid).
    // R is the region's own: unreachableRadius() = its extent (regionExtent: the largest distance of its frontier
    // cells' centres from its centre) + unreachable_margin_m (SKID_COOP_UNREACHABLE_MARGIN_M, default 0.45 m: half
    // the ANYmal C's foot spacing, 0.9 m, config/art/anymal_c/adapter.yaml footprint_half_length_m; a robot whose body
    // centre is that far beyond the outermost frontier cell still has its feet on the region's edge).
    // GY0ilI robot2: after its fall ART refused goals 34-39 (no_known_ground, 698-727 s) next to robot3:9:20, given
    // back only at 727.9 s as no_progress, and the next rounds kept it within 5 m of the fall slope (to 900 s).
    // Off: the steer does not read these inputs and the agent has no such zone.
    bool unreachable_giveback = false;
    // no_motion give-back, default off (SKID_COOP_NO_MOTION_GIVEBACK): on the way to its region, a robot that has not
    // got 1 m away from one place for no_progress_s gives the region back ("no_motion", with its zone). no_progress measures
    // the PLANNED way, which a new plan can shorten while the robot stands still (mine: 23.3 -> 20.7 m and
    // 25.1 -> 23.9 m during 138 s without a move; every fall started the 60 s again).
    bool no_motion_giveback = false;
    double no_motion_m = 1.0;
    // no_route give-back, default off (SKID_ROUTE_RECHECK): the planner says that no way to the region is left (its
    // route's edges are blocked on the map of now and there is no other route, or its goal ended twice in one place), or
    // it has had no path at all for no_route_no_path_s while the robot stood: the region goes back at once, and no
    // region in its zone is bid on until the planner takes the word back (Agent::avoid without an end, endAvoids).
    bool no_route_giveback = false;
    double no_route_no_path_s = 10.0;
    int unreachable_k = 3;
    double unreachable_no_path_s = 60.0;
    double unreachable_margin_m = 0.45;
    double unreachable_block_s = 300.0;
    double unreachableRadius(double extent_m) const { return std::max(0.0, extent_m) + unreachable_margin_m; }
    // agreed-region fix, default off (SKID_COOP_AGREED_REGION): the robot holds the region the agreement gave it, not
    // whichever region of its latest 5 s plan lies within match_radius_m of it (4eTueu: the drone flew over the agreed
    // centre while the re-matched region's frontier stayed 12 m ahead, so it never "arrived"; robot1 gave back two agreed
    // regions after 0.0 s because the plan made before the assignment had no region there). With the fix:
    //   arrival = straight distance to the agreed centre <= near_region_m;
    //   done ("done") when the unseen rest of the agreed region's predicted gain is below min_gain_m3, the size below
    //     which the planner drops a region (regions.cpp, the region filter), so it would no longer be a region;
    //   consumed ("consumed") when a plan made after the assignment has no region within match_radius_m of the centre;
    //     a plan made before it does not decide (logged "unmatched", checked again at the next plan);
    //   while unmatched the target is the agreed centre itself.
    bool agreed_region = false;
    // consumed-confirm fix, default 1 = off (SKID_COOP_CONSUMED_CONFIRM=on sets 3): with agreed_region, "consumed"
    // needs this many plans in a row, all made after the assignment, without a region within match_radius_m of the agreed
    // centre; a plan that has one starts the count again. A region drops out of a plan when its way is infinite, not
    // only when it is mapped, and the ways flicker between 5 s plans (run 11: robot1's way to P planned / none
    // at 311.6 / 316.6 / 326.6 / 331.6 / 336.6 s; robot1 gave back robot2:2:4 as consumed after 4.0 s, one plan, with
    // 74.75 of 5181.95 m3 seen). 1: one such plan decides (the behaviour before).
    int consumed_confirm_plans = 1;
    // idle round, default off (SKID_COOP_IDLE_ROUND): rounds start only on join, give-back, a teammate's newer round
    // or parting from a meeting, so a robot that came out of a round with an empty bundle waits for a teammate's
    // event while its map grows. With the option it starts a round itself: no assignment for 2 x start_after_s (the
    // steer's no_region time), its map has grown since the last round, at most one per start_after_s (IdleRound).
    bool idle_round = false;
    // SKID_COOP_IDLE_GAP: idle rounds also keep auction_min_gap_s from the last round of any cause and from the last
    // idle round (off: start_after_s only; a recorded run: 10 idle rounds 5.2 s apart while the team waited for a fusion).
    bool idle_gap = false;
    // Planned meetings (SKID_MEET, default off; meet.hpp). At every whole-team meeting the team agrees the next one,
    // place P and time t_meet, and each robot's bundle holds only regions it can cover and still reach P by t_meet.
    //   off       no meetings (today's behaviour; nothing below is used)
    //   periodic  t_meet = the time of agreement + max_gap_s; P by the P rule (meet.hpp)
    //   opportunistic  no planned P/t_meet; an accepted registration while RSSI arrival hold is active
    //                  triggers a fresh CBBA round.
    std::string meet_mode = "off";
    double max_gap_s = 360.0;          // bundle_max (3) x tau_s (120 s): past that a bundle's value is below e^-3
    double meet_wait_s = 200.0;        // at a meeting at most this long after t_meet (SKID_WHOLE_TEAM_MAX_WAIT_S)
    double meet_margin_s = 60.0;       // slack on the way back to P (no_progress_s, the slack a predicted arrival has)
    double meet_stand_s = 25.0;        // at P this long before the next one is planned (WaitConfig dwell 10 s + one
                                       // guided check 15 s: the registration's time at a meeting)
    double heard_s = 3.0;              // a teammate is in range while one of its messages is at most this old (three
                                       // coop_auction heartbeats)
    // Meeting rules R1-R4 (run 12 plan item 9; each its own switch, default off = the behaviour before):
    // R1 meet_ways_only (SKID_MEET_WAYS_ONLY): a bundle is possible when its ways (to and between its regions) + the
    //    way back to P + meet_margin_s fit in the time left; the predicted mapping time (gain / rate, over-predicted)
    //    no longer counts there. The value still discounts by it, so big regions still rank first.
    // R2 meet_timebox (SKID_MEET_TIMEBOX): the robot goes to P only at its latest departure (t_meet - way to P / speed
    //    - meet_margin_s), leaving an unfinished region then; an empty bundle no longer sends it to P ("no_region").
    // R3 meet_refill (SKID_MEET_REFILL): apart and not yet going to P, a robot with no assignment for 2 x
    //    start_after_s starts a round itself (an idle round under the meeting: the round's deadline keeps only
    //    regions it can still do); its map need not have grown, at most one per meet_refill_period_s then.
    // R4 meet_window (SKID_MEET_WINDOW): arriving within near_region_m of P counts only from t_meet - meet_window_s
    //    on (before that the robot stays apart and keeps bidding); while gathering, a robot whose way to P is beyond
    //    match_radius_m is steered back to P (it does not leave the gathering while the next meeting is agreed: it
    //    would drop the agreement's messages and could take the default while the others take the COMMIT).
    bool meet_ways_only = false;
    bool meet_timebox = false;
    bool meet_refill = false;
    double meet_refill_period_s = 30.0;
    bool meet_window = false;
    // meeting co-presence (SKID_MEET_COPRESENCE, run12_plan row 20; default off): a gathered robot acknowledges the
    // next meeting (the proposer too) only while within near_region_m of P, and the team parts only when every robot's
    // acknowledgement is at most meet_copresence_s old (3 ACK periods), i.e. all are at P at the same time; while
    // gathering there are no wait excursions and a robot beyond near_region_m (not match_radius_m) is pulled back to P.
    bool meet_copresence = false;
    // release on arrival (SKID_COOP_RELEASE_ON_ARRIVAL, default off = the region stays held as before).
    // Phases assigned_travel -> free_explore -> auction_pending, each change logged with
    // its reason ("phase:<name>:<reason>"). On arrival (near_region_m, as "near") the steering target and the held
    // region are dropped without a new round and the local planner explores freely. One auction is asked for on:
    //   fusion             a natural meeting (the node's fusion_complete): after the pose-graph update and a fresh
    //                      teammate map, or fusion_wait_s at the latest (FusionAuction; the node's round, none added)
    //   timer              free_explore_s in free_explore (0 = off, the default: no fixed clock)
    //   stall              the robot's own map has not grown for no_progress_s in free_explore
    //   frontier_exhausted the exploration planner has had no path for free_exhausted_s, counted from the arrival
    // Before arrival the give-backs of assigned_travel are unchanged (no_progress, past_predicted_arrival, ...).
    // A round a teammate starts while this robot explores freely does not steer it (taken at its own next auction).
    bool release_on_arrival = false;
    double free_explore_s = 0.0;
    double fusion_wait_s = 30.0;       // bounded wait for the re-optimized map at a natural meeting
    double free_exhausted_s = 20.0;    // = unreachable_no_path_s
    double meet_copresence_s = 3.0;
    double meet_window_s = 60.0;       // = meet_margin_s: a robot that leaves at its latest departure arrives then
    // R5 meet_near (SKID_MEET_NEAR): the candidates for the next meeting always include the meet_near_n region centres
    //    nearest to the current P (at least match_radius_m from it), past the surface-median filter and the 8-nearest
    //    cut. The team stands at P when the proposer proposes, so these are the places the slowest robot can still
    //    reach in time; without them every kept candidate can be too far and the meeting stays at P (ZyEzh4 189 s:
    //    3 kept, 62-80 m, ANYmal 0.19 m/s -> "stay").
    bool meet_near = false;
    int meet_near_n = 2;
    bool meetOn() const { return meet_mode == "periodic"; }
    double min_unknown_area_m2 = 30.0; // a frontier is beside a connected unknown area at least this large
    double min_gain_m3 = 300.0;        // regions with less gain (for this robot) are dropped
    double start_after_s = 5.0;        // drive after this long even without an answer
    int bundle_max = 3;                // ordered list of at most this many regions
    // region matching between robots (cbba.hpp). true (default since 2026-12-18): one to one, closest pairs within
    // match_radius_m first, a key never holds two regions of the same robot. false: the first rule (keys by gain
    // within match_radius_m, every own region to the nearest key): in the replay 46-74 % of a robot's regions shared
    // a key with another of its own and were never bid on
    bool match_one_to_one = true;

    // grids of the offline test (feas2x.py / feas3x.py / ter.py)
    double cell_m = 0.8;               // coop_known cell (the planners' announced cells)
    double path_cell_m = 0.4;          // shortest-path grid
    double terrain_cell_m = 0.2;       // height grid of the robot's own clouds
    double terrain_resend_m = 0.03;    // a terrain cell is sent again when ground or step moved this far from the
                                       // value last sent
    double terrain_resend_grad = 0.04; // ... or its gradient (dz/dx or dz/dy) this far (3 cm over the 0.75 m radius)
    SlopeFit terrain_fit;              // set from the ANYmal's config (readRobotConfig: fit); default none
    double pad_m = 24.0;               // the map grid reaches this far beyond the known cells
    double band_cells = 3;             // columns are judged on this many cells above the ground cell
    // air band fix, default 0 = off (SKID_COOP_AIR_BAND=on sets 5.0, the aerial bridge's max_agl): a drone's column
    // is passable when any cell from the band's second cell up to this height above the column's ground is known free
    // (not a surface); off: the band's 2nd-3rd cells (about 1.6-3.2 m above the ground) must be known and hold no
    // surface. With the band alone, walls, hedges and slopes the drone flies over close it in: run 11 robot3,
    // rounds 5 and 6 (627.61, 677.40 s) planned 0 regions and no way to P (replay at 627.6 s: 1,995 of 21,909
    // passable path nodes within 60 m reached, 18,116 at 620 s).
    double air_band_top_m = 0.0;
    // gain envelope fix, default off (SKID_COOP_GAIN_ENVELOPE): a region's gain is the unknown voxels the rays from
    // its viewpoints reach (regions.cpp, gain); unknown voxels let the rays through and nothing capped their height,
    // so a viewpoint on a roof or canopy (a column's "ground" where no terrain cell is known) counted the air above it.
    // With the fix a voxel counts only up to its column's ground + the highest sensor height the robot takes (air:
    // air_band_top_m when set (SKID_DRONE_MAX_AGL), else the 4 m sensor-height clamp; ground: its sensor height) +
    // range x sin(v_fov / 2): above that the robot cannot see it from anywhere it can be. No new constant.
    // Run 13 Cpx2cg drone, robot3:4:10 replayed (rekey_replay / gain_replay): 5809 -> 3741 m3 predicted, the 573 m3
    // seen unchanged (every removed voxel stayed unseen to 798 s).
    bool gain_envelope = false;
    double terrain_radius_m = 12.0;    // own scan points used for terrain up to this range
    double body_clear_m = 1.1;         // scan points this close (xy) to a robot are the robot itself
    double ray_step_deg = 2.5;         // angular spacing of the gain rays (offline); the planners' 5 deg undercounts
    double ray_step_m = 0.4;           // sample spacing along a ray
    int viewpoints_max = 3;            // gain from up to this many viewpoints on the region
    int viewpoint_candidates = 6;      // candidate viewpoints tried per region
    double viewpoint_min_new_m3 = 100; // a 2nd / 3rd viewpoint must add at least this much
    int headings_narrow = 8;           // a sensor narrower than 360 deg: best of this many headings
    int min_region_cells = 5;          // frontier groups with fewer cells are ignored
    double snap_m = 2.0;               // a point snaps to the nearest passable path node within this
    double start_free_m = 1.2;         // around the robot's own position the path grid is passable
    double track_clear_m = 0.4;        // ground within this of a (same-or-stricter) robot's track is passable
    double min_bid = 1.0;              // marginal gains at or below this (m3) are no bid
};

// The planner's LiDAR model (gbplanner_config.yaml SensorParams of the platform's first sensor).
struct SensorModel
{
    double h_fov_deg = 360.0;
    double v_fov_deg = 45.0;
    double range_m = 20.0;
    bool full_circle() const { return h_fov_deg >= 359.9; }
};

// What ground the robot can take.
struct Body
{
    enum class Slope { kPlane, kEdge };
    bool air = false;                   // drone: known free space at flight height
    double step_m = 0.15;               // highest step (obstacle height)
    // kPlane (ANYmal, ART's SlopeMotionValidator): the sender's terrain plane at both ends of an edge, its slope
    //   along and across the motion against along_deg / across_deg; within start_free_m of the robot at most
    //   start_free_max_deg both ways (leaving steep ground)
    // kEdge (GBPlanner's getProjectedEdgeStatus, max_inclination): rise over run between the edge's ground points
    //   (spacing 2 x the map voxel: edge_spacing_m) against along_deg; nothing across (across_deg 90)
    Slope slope = Slope::kEdge;
    double along_deg = 25.0;            // steepest slope along the motion
    double across_deg = 90.0;           // steepest slope across the motion
    double start_free_m = 0.0;
    double start_free_max_deg = 0.0;
    double edge_spacing_m = 0.4;
    double half_width_m = 0.47;         // obstacles are inflated by this
    // same or stricter limits than `o`: ground o has driven over is passable for this robot (never for a drone)
    bool atLeastAsStrictAs(const Body& o) const
    {
        return !air && !o.air && step_m <= o.step_m + 1e-9 && along_deg <= o.along_deg + 1e-9 &&
               across_deg <= o.across_deg + 1e-9;
    }
};

struct RobotConfig
{
    std::string platform;               // scout | anymal_c | drone
    SensorModel sensor;
    Body body;
    bool limit_first_region = false;    // ANYmal: first region within Params::first_limit_s (lifted if none)
    SlopeFit fit;                       // slope: plane: the terrain plane its limits are defined on
};

// SensorParams of the first entry of sensor_list in a gbplanner_config.yaml (fov / max_range; rad(...) expressions of
// pi as the planner configs write them). Throws std::runtime_error when the file or the entries are missing.
SensorModel readGbplannerSensor(const std::string& path);

// A coop robot file (flat "key: value" lines, '#' comments; paths relative to this file):
//   platform, planner_config, air, step_m, half_width_m, limit_first_region, slope (plane | edge).
//   slope: edge  along_deg = planner_config max_inclination, edge_spacing_m = 2 x tsdf_voxel_size of
//                voxblox_config.yaml beside it
//   slope: plane art_launch (robot.launch: the tbai defaults of slope_along_deg, slope_cross_deg, slope_fit_radius_m,
//                slope_start_free_max_deg), art_planner (art_planner.yaml: start_free_m, torso length / width),
//                art_patch (art_planner.patch: fit_object_m default)
// The sensor is read from planner_config. Throws std::runtime_error.
RobotConfig readRobotConfig(const std::string& path);

}  // namespace coop
}  // namespace skid_slam
