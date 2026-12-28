// CBBA agreement between robots. See cbba.hpp.
#include "skid_slam/coop/cbba.hpp"

#include <algorithm>
#include <functional>
#include <cmath>
#include <limits>
#include <numeric>

namespace skid_slam {
namespace coop {

namespace {
constexpr double kEps = 1e-9;
double at(const Stamps& s, const std::string& r)
{
    auto it = s.find(r);
    return it == s.end() ? -std::numeric_limits<double>::infinity() : it->second;
}
}  // namespace

Action decide(const std::string& k, const std::string& i, const std::string& zk, double yk, const std::string& zi,
              double yi, const Stamps& sk, const Stamps& si)
{
    // newer: k's information about robot m is newer than i's
    auto newer = [&](const std::string& m) { return at(sk, m) > at(si, m); };
    // k's bid beats i's (ties: smaller robot name)
    const bool higher = yk > yi + kEps || (std::fabs(yk - yi) <= kEps && !zk.empty() && !zi.empty() && zk < zi);
    const bool zi_none = zi.empty(), zk_none = zk.empty();
    if (zk == k) {
        if (zi == i) return higher ? Action::Update : Action::Leave;
        if (zi == k) return Action::Update;
        if (zi_none) return Action::Update;
        return (newer(zi) || higher) ? Action::Update : Action::Leave;  // zi = m
    }
    if (zk == i) {
        if (zi == i) return Action::Leave;
        if (zi == k) return Action::Reset;
        if (zi_none) return Action::Leave;
        return newer(zi) ? Action::Reset : Action::Leave;  // zi = m
    }
    if (!zk_none) {  // zk = m, not i or k
        const std::string& m = zk;
        if (zi == i) return (newer(m) && higher) ? Action::Update : Action::Leave;
        if (zi == k) return newer(m) ? Action::Update : Action::Reset;
        if (zi == m) return newer(m) ? Action::Update : Action::Leave;
        if (zi_none) return newer(m) ? Action::Update : Action::Leave;
        // zi = n, not i, k, m
        const std::string& n = zi;
        if (newer(m) && newer(n)) return Action::Update;
        if (newer(m) && higher) return Action::Update;
        if (newer(n) && at(si, m) > at(sk, m)) return Action::Reset;
        return Action::Leave;
    }
    // zk none
    if (zi == i) return Action::Leave;
    if (zi == k) return Action::Update;
    if (zi_none) return Action::Leave;
    return newer(zi) ? Action::Update : Action::Leave;  // zi = m
}

// ---------------------------------------------------------------------------------------------------------------
Agent::Agent(std::string name, const Params& P, const Body& body, Compute compute)
    : name_(std::move(name)), P_(P), body_(body), compute_(std::move(compute))
{
}

std::string Agent::winner(const std::string& key) const
{
    auto it = z_.find(key);
    return it == z_.end() ? "" : it->second;
}
double Agent::bid(const std::string& key) const
{
    auto it = y_.find(key);
    return it == y_.end() ? 0.0 : it->second;
}
std::vector<std::string> Agent::keys() const { return reps_; }
std::optional<Eigen::Vector2d> Agent::keyCentre(const std::string& key) const
{
    auto it = rep_pos_.find(key);
    if (it == rep_pos_.end()) return std::nullopt;
    return it->second;
}
int Agent::ownRegionOf(const std::string& key) const
{
    auto it = own_of_rep_.find(key);
    return it == own_of_rep_.end() ? -1 : it->second;
}

void Agent::setTeam(double now, const std::map<std::string, Eigen::Matrix4d>& T, bool join_round)
{
    now_ = std::max(now_, now);
    bool fresh = false;
    for (const auto& kv : T)
        if (kv.first != name_ && !team_.count(kv.first)) fresh = true;
    const bool first = team_.empty();
    team_.clear();
    for (const auto& kv : T)
        if (kv.first != name_) team_[kv.first] = kv.second;
    if (!fresh) {
        recomputeReps();  // refined transforms move the teammates' regions
        releaseLost();
        buildBundle();
        return;
    }
    if (!join_round) return;  // the caller starts the round
    if (first || round_ == 0) enterRound(round_ + 1, now, false, "join");
    else if (now - round_start_ >= P_.start_after_s) enterRound(round_ + 1, now, driving_, "join");
    else changed(now);  // a young round takes the newcomer in
}

void Agent::avoid(const Eigen::Vector2d& centre, double radius_m, double until)
{
    avoid_.push_back({centre, radius_m, until});
}

void Agent::endAvoids()
{
    avoid_.erase(std::remove_if(avoid_.begin(), avoid_.end(), [](const Zone& z) { return std::isinf(z.until); }), avoid_.end());
}

bool Agent::avoided(const Eigen::Vector2d& c) const
{
    for (const auto& a : avoid_)
        if (a.until > now_ && (c - a.centre).norm() <= a.radius_m) return true;
    return false;
}

void Agent::trigger(double now, const std::string& reason)
{
    now_ = std::max(now_, now);
    if (reason == "exhausted" && last_target_) exhausted_.push_back(*last_target_);
    enterRound(round_ + 1, now, false, reason);
}

void Agent::enterRound(std::uint32_t r, double now, bool busy, const std::string& reason)
{
    std::optional<Eigen::Vector2d> pin = (busy && driving_) ? last_target_ : std::nullopt;
    if (P_.keep_target && busy && hold_) pin = hold_;  // travelling: whatever the last round did with the pin
    // free_local: a free explorer in a teammate's round claims its surroundings only, and has no region to keep
    local_c_ = (P_.free_local && busy && free_at_) ? free_at_ : std::nullopt;
    if (local_c_) pin.reset();
    role_ = !busy ? (reason == "fusion_join" ? "participant" : "starter")
                  : local_c_ ? "free_local" : (P_.keep_target && hold_) ? "traveller_kept" : "adopt";
    if (!busy && reason != "fusion_join") heard_from_.clear();
    round_ = r;
    round_start_ = now;
    ++rounds_;
    last_reason_ = reason;
    ads_.clear();
    y_.clear();
    z_.clear();
    s_.clear();
    b_.clear();
    p_.clear();
    agree_.clear();
    pinned_.clear();
    pin_c_.reset();
    driving_ = false;
    lifted_ = false;
    sits_ = sit_out_;
    own_ = compute_ ? compute_() : OwnRegions();
    auto& mine = ads_[name_];
    // as the teammates will see them (float on the wire), so that every robot orders the regions alike
    for (std::size_t i = 0; i < own_.centre.size(); ++i)
        mine.push_back({name_ + ":" + std::to_string(r) + ":" + std::to_string(i), own_.centre[i].cast<float>().cast<double>(),
                        double(float(own_.gain_m3[i]))});
    recomputeReps();
    if (pin) {  // a busy robot keeps its first region: the key of its own region nearest the old target
        double best = P_.match_radius_m;
        for (const auto& kv : own_of_rep_) {
            const Eigen::Vector2d& c = own_.centre[kv.second];
            double d = (c - *pin).norm();
            if (avoided(c)) continue;  // unreachable_giveback: not in a zone it gave back as unreachable
            if (P_.no_exhausted_pin) {  // nearer a spot it gave back as exhausted than its old target: not pinned
                bool spent = false;
                for (const auto& e : exhausted_) spent = spent || (c - e).norm() < d;
                if (spent) continue;
            }
            if (d <= best) { best = d; pinned_ = kv.first; }
        }
        if (!pinned_.empty()) driving_ = true;  // it is already on its way
        if (!pinned_.empty() && P_.keep_target && hold_) pin_c_ = *pin;
    }
    buildBundle();
    changed(now);
}

void Agent::recomputeReps()
{
    struct A { std::string key; Eigen::Vector2d c; double g; };
    std::vector<A> all;
    for (const auto& kv : ads_) {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        if (kv.first != name_) {
            auto t = team_.find(kv.first);
            if (t == team_.end()) continue;
            T = t->second;
        }
        for (const auto& a : kv.second) {
            Eigen::Vector4d p = T * Eigen::Vector4d(a.centre.x(), a.centre.y(), 0, 1);
            all.push_back({a.key, p.head<2>(), a.gain_m3});
        }
    }
    std::sort(all.begin(), all.end(), [](const A& a, const A& b) { return a.g != b.g ? a.g > b.g : a.key < b.key; });
    reps_.clear();
    rep_pos_.clear();
    own_of_rep_.clear();
    rep_at_.clear();
    own_key_.assign(own_.centre.size(), "");
    auto ownIndex = [&](const std::string& key) {  // "<name>:<round>:<i>" of this robot -> i
        if (key.compare(0, name_.size() + 1, name_ + ":") != 0) return -1;
        return std::stoi(key.substr(key.rfind(':') + 1));
    };
    auto robotOf = [](const std::string& key) { return key.substr(0, key.find(':')); };
    if (P_.match_one_to_one) {
        // closest pairs of different robots first; two groups join only when they share no robot. The group's key
        // is its largest-gain member (the first in `all`).
        std::vector<int> grp(all.size());
        std::vector<std::set<std::string>> robots(all.size());
        for (std::size_t i = 0; i < all.size(); ++i) { grp[i] = int(i); robots[i] = {robotOf(all[i].key)}; }
        std::function<int(int)> find = [&](int i) { return grp[i] == i ? i : grp[i] = find(grp[i]); };
        struct Pr { double d; std::size_t a, b; };
        std::vector<Pr> pr;
        for (std::size_t a = 0; a < all.size(); ++a)
            for (std::size_t b = a + 1; b < all.size(); ++b) {
                if (robotOf(all[a].key) == robotOf(all[b].key)) continue;
                double d = (all[a].c - all[b].c).norm();
                if (d <= P_.match_radius_m) pr.push_back({d, a, b});
            }
        std::sort(pr.begin(), pr.end(), [](const Pr& x, const Pr& y) { return x.d != y.d ? x.d < y.d : (x.a != y.a ? x.a < y.a : x.b < y.b); });
        for (const auto& q : pr) {
            int ra = find(int(q.a)), rb = find(int(q.b));
            if (ra == rb) continue;
            bool clash = false;
            for (const auto& r : robots[rb])
                if (robots[ra].count(r)) clash = true;
            if (clash) continue;
            int lo = std::min(ra, rb), hi = std::max(ra, rb);  // lower index = larger gain = the key
            grp[hi] = lo;
            robots[lo].insert(robots[hi].begin(), robots[hi].end());
        }
        for (std::size_t i = 0; i < all.size(); ++i)
            if (find(int(i)) == int(i)) { reps_.push_back(all[i].key); rep_pos_[all[i].key] = all[i].c; }
        if (P_.target_spacing)
            for (std::size_t i = 0; i < all.size(); ++i) rep_at_[all[find(int(i))].key][robotOf(all[i].key)] = all[i].c;
        for (std::size_t i = 0; i < all.size(); ++i) {
            int o = ownIndex(all[i].key);
            if (o < 0 || o >= int(own_key_.size())) continue;
            const std::string& key = all[find(int(i))].key;
            own_key_[o] = key;
            own_of_rep_[key] = o;
        }
    } else {
        for (const auto& a : all) {
            bool far = true;
            for (const auto& r : reps_)
                if ((rep_pos_[r] - a.c).norm() <= P_.match_radius_m) { far = false; break; }
            if (far) { reps_.push_back(a.key); rep_pos_[a.key] = a.c; }
        }
        std::map<std::string, double> best_gain;
        for (std::size_t i = 0; i < own_.centre.size(); ++i) {
            std::string key;
            double bd = P_.match_radius_m + kEps;
            for (const auto& r : reps_) {
                double d = (rep_pos_[r] - own_.centre[i]).norm();
                if (d <= bd) { bd = d; key = r; }
            }
            if (key.empty()) continue;
            own_key_[i] = key;
            if (!best_gain.count(key) || own_.gain_m3[i] > best_gain[key]) { best_gain[key] = own_.gain_m3[i]; own_of_rep_[key] = int(i); }
        }
    }
    if (!pinned_.empty() && !own_of_rep_.count(pinned_)) {  // the pinned key was merged into another key
        std::string moved;
        for (const auto& b : b_)
            if (b == pinned_) moved = b;
        pinned_.clear();
        if (P_.keep_target && pin_c_) {  // the held region under its new key (p3WO9U 468.8 s: the pin ended here)
            double best = P_.match_radius_m;
            for (std::size_t i = 0; i < own_.centre.size() && i < own_key_.size(); ++i) {
                const double d = (own_.centre[i] - *pin_c_).norm();
                if (d <= best && !own_key_[i].empty() && own_of_rep_.count(own_key_[i]) && !avoided(own_.centre[i])) {
                    best = d;
                    pinned_ = own_key_[i];
                }
            }
        }
    }
}

std::string Agent::spacedOut(const std::string& key, const Eigen::Vector2d& centre, double y) const
{
    if (!P_.target_spacing) return {};
    for (const auto& kv : rep_at_) {
        if (kv.first == key) continue;
        const std::string z = winner(kv.first);
        if (z.empty() || z == name_) continue;
        const auto at_z = kv.second.find(z);  // where the winner drives to: its own region of that key
        if (at_z == kv.second.end() || (at_z->second - centre).norm() > P_.match_radius_m) continue;
        const double yo = bid(kv.first);
        if (yo > y + kEps || (std::fabs(yo - y) <= kEps && z < name_)) return kv.first;
    }
    return {};
}

bool Agent::waitsFor(const std::string& mate, double now) const
{
    if (!P_.heard_only) return true;
    const auto h = heard_at_.find(mate);
    return h == heard_at_.end() || now - h->second <= P_.heard_within_s;
}

void Agent::releaseLost()
{
    std::size_t n = 0;
    for (; n < b_.size(); ++n) {
        if (winner(b_[n]) != name_ || !own_of_rep_.count(b_[n])) break;
        if (!spacedOut(b_[n], own_.centre[own_of_rep_[b_[n]]], bid(b_[n])).empty()) break;
    }
    if (n == b_.size()) return;
    for (std::size_t j = n; j < b_.size(); ++j) {
        const std::string& k = b_[j];
        if (winner(k) == name_) { y_[k] = 0; z_[k] = ""; }
        if (k == pinned_) pinned_.clear();
    }
    std::set<std::string> keep(b_.begin(), b_.begin() + n);
    b_.resize(n);
    std::vector<std::string> np;
    for (const auto& k : p_)
        if (keep.count(k)) np.push_back(k);
    p_.swap(np);
}

void Agent::buildBundle()
{
    if (!own_.value || sits_) return;
    auto own_path = [&](const std::vector<std::string>& p) {
        std::vector<int> o;
        for (const auto& k : p) o.push_back(own_of_rep_.at(k));
        return o;
    };
    if (!pinned_.empty() && b_.empty() && own_of_rep_.count(pinned_) && !avoided(own_.centre[own_of_rep_[pinned_]])) {
        double v = own_.value({own_of_rep_[pinned_]});
        const bool kept = P_.keep_target && pin_c_;  // the first-region limit does not take a held region away
        if (!std::isfinite(v) && kept) v = 0;
        if (std::isfinite(v) && spacedOut(pinned_, own_.centre[own_of_rep_[pinned_]], kPin + v).empty()) {
            b_.push_back(pinned_);
            p_.push_back(pinned_);
            y_[pinned_] = kPin + v;
            z_[pinned_] = name_;
        }
    }
    while (int(b_.size()) < P_.bundle_max) {
        const double base = own_.value(own_path(p_));
        if (!std::isfinite(base)) break;  // keep_target: a held region outside the limit, nothing is added after it
        double cap = std::numeric_limits<double>::infinity();
        for (const auto& k : b_) cap = std::min(cap, y_[k]);
        double bg = P_.min_bid;
        std::string bj;
        std::size_t bpos = 0;
        const std::size_t first = (!p_.empty() && p_[0] == pinned_) ? 1 : 0;
        for (const auto& kv : own_of_rep_) {
            const std::string& j = kv.first;
            if (std::find(b_.begin(), b_.end(), j) != b_.end()) continue;
            if (!avoid_.empty() && avoided(own_.centre[kv.second])) continue;  // unreachable_giveback
            if (local_c_ && (own_.centre[kv.second] - *local_c_).norm() > P_.near_region_m) continue;  // free_local
            double g = -std::numeric_limits<double>::infinity();
            std::size_t gp = first;
            for (std::size_t pos = first; pos <= p_.size(); ++pos) {
                std::vector<std::string> q = p_;
                q.insert(q.begin() + pos, j);
                double v = own_.value(own_path(q)) - base;
                if (v > g) { g = v; gp = pos; }
            }
            g = std::min(g, cap);  // diminishing marginal gain, as CBBA needs
            if (local_c_ && g > P_.min_bid) g += kPin;  // free_local: no teammate wins around a free explorer
            const double y = bid(j);
            const std::string z = winner(j);
            if (!spacedOut(j, own_.centre[kv.second], g).empty()) continue;
            const bool beats = g > y + kEps || (std::fabs(g - y) <= kEps && !z.empty() && name_ < z);
            if (beats && g > bg) { bg = g; bj = j; bpos = gp; }
        }
        if (bj.empty()) break;
        b_.push_back(bj);
        p_.insert(p_.begin() + bpos, bj);
        y_[bj] = bg;
        z_[bj] = name_;
    }
}

bool Agent::agreesWith(const AuctionMsg& m) const
{
    if (m.round != round_) return false;
    for (const auto& e : m.bids) {
        auto it = z_.find(e.key);
        if (it == z_.end()) {
            if (!e.z.empty()) return false;
            continue;
        }
        if (it->second != e.z) return false;
    }
    for (const auto& k : b_) {  // the sender must know of every region this robot holds
        bool seen = false;
        for (const auto& e : m.bids)
            if (e.key == k) { seen = e.z == name_; break; }
        if (!seen) return false;
    }
    return true;
}

void Agent::join(const AuctionMsg& m, double now, const std::string& reason)
{
    now_ = std::max(now_, now);
    if (m.sender == name_ || !team_.count(m.sender)) return;
    if (m.round > round_) {
        heard_from_ = m.sender;
        enterRound(m.round, now, false, reason);
    }
    receive(m, now);
}

void Agent::receive(const AuctionMsg& m, double now)
{
    now_ = std::max(now_, now);
    if (m.sender == name_ || !team_.count(m.sender)) return;
    heard_at_[m.sender] = now;
    if (m.round < round_) { dirty_ = true; return; }  // it will catch up from this robot's next message
    if (m.round > round_) {
        heard_from_ = m.sender;
        enterRound(m.round, now, true, "adopt");
    }
    const std::string& k = m.sender;
    if (m.stamp < at(s_, k)) return;  // older than what this robot already knows of k
    // the sender's regions
    auto& ad = ads_[k];
    bool ads_changed = ad.size() != m.ads.size();
    for (std::size_t j = 0; !ads_changed && j < ad.size(); ++j)
        ads_changed = ad[j].key != m.ads[j].key || (ad[j].centre - m.ads[j].centre).norm() > 1e-6;
    if (ads_changed) {
        ad = m.ads;
        recomputeReps();
        releaseLost();
    }
    const auto before_z = z_;
    const auto before_p = p_;
    Stamps sk = m.stamps;
    sk[k] = m.stamp;
    for (const auto& e : m.bids) {
        Action a = decide(k, name_, e.z, e.y, winner(e.key), bid(e.key), sk, s_);
        if (a == Action::Update) { y_[e.key] = e.y; z_[e.key] = e.z; }
        else if (a == Action::Reset) { y_[e.key] = 0; z_[e.key] = ""; }
    }
    for (const auto& kv : sk)
        if (kv.first != name_) s_[kv.first] = std::max(at(s_, kv.first), kv.second);
    releaseLost();
    buildBundle();
    if (agreesWith(m)) agree_.insert(k);
    else agree_.erase(k);
    if (z_ != before_z || p_ != before_p || ads_changed) {
        changed(now);
        agree_.clear();  // what the teammates said no longer covers this state
        if (agreesWith(m)) agree_.insert(k);
    }
}

std::optional<AuctionMsg> Agent::poll(double now)
{
    now_ = std::max(now_, now);
    if (round_ == 0 || team_.empty()) return std::nullopt;
    if (!((dirty_ && now - last_sent_ >= min_gap_s) || now - last_sent_ >= heartbeat_s)) return std::nullopt;
    AuctionMsg m;
    m.sender = name_;
    m.round = round_;
    m.stamp = now;
    m.body = body_;
    m.stamps = s_;
    m.stamps[name_] = now;
    m.ads = ads_[name_];
    std::set<std::string> ks(reps_.begin(), reps_.end());
    for (const auto& kv : z_) ks.insert(kv.first);
    for (const auto& key : ks) m.bids.push_back({key, bid(key), winner(key)});
    m.path = p_;
    last_sent_ = now;
    dirty_ = false;
    return m;
}

std::optional<Agent::Target> Agent::target(double now)
{
    now_ = std::max(now_, now);
    if (p_.empty() && !lifted_ && own_.lift && now - round_start_ >= P_.start_after_s) {
        lifted_ = true;
        if (own_.lift()) {
            buildBundle();
            changed(now);
        }
    }
    if (p_.empty()) return std::nullopt;
    bool all = !team_.empty(), any = false;
    for (const auto& kv : team_) {
        if (!waitsFor(kv.first, now)) continue;
        any = true;
        if (!agree_.count(kv.first)) all = false;
    }
    if (!driving_ && !all && now - round_start_ < P_.start_after_s) return std::nullopt;
    driving_ = true;
    Target t;
    t.key = p_[0];
    t.region = own_of_rep_.at(t.key);
    t.centre = own_.centre[t.region];
    t.agreed = all && any;
    last_target_ = t.centre;
    return t;
}

}  // namespace coop
}  // namespace skid_slam
