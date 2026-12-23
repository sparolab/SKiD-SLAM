// Keyframe retrieval: a descriptor database that returns loop candidates {id, score, yaw}.
//
// Two implementations:
//   SOLiD  (default; the behaviour before): solid::Database, R-SOLiD L2-normalized, KD-tree knn, cosine score.
//   InLiER (needs SKID_WITH_INLIER): inlier::Matcher, BEAM score of the tokens against every eligible keyframe,
//          negative scores clamped to 0 (as the exploration framework's official_commerge_server inlierAffinity()).
#pragma once

#include <functional>
#include <memory>
#include <vector>

#include <solid/config.hpp>

#include "skid_slam/core/descriptor.hpp"

namespace skid_slam {

struct RetrievalCandidate
{
    int id = 0;          // id passed to add()
    float score = 0;     // similarity, higher = better (SOLiD: cosine; InLiER: BEAM score)
    float yaw_rad = 0;   // relative yaw of the query w.r.t. the candidate, in (-pi, pi]
};

class RetrievalDatabase
{
public:
    // eligible(id): whether a stored keyframe may be returned. Implementations may use it to skip work and
    // keep their top-k free for eligible keyframes; the SOLiD database ignores it (as before), so the caller
    // still has to filter the result.
    using Eligible = std::function<bool(int)>;

    virtual ~RetrievalDatabase() = default;
    virtual DescriptorType type() const = 0;
    virtual void add(int id, const KeyframeDescriptor& descriptor) = 0;
    // Candidates sorted by score (descending), gated by the implementation's threshold.
    virtual std::vector<RetrievalCandidate> query(const KeyframeDescriptor& descriptor,
                                                  const Eligible& eligible = nullptr) const = 0;
    virtual size_t size() const = 0;
};

// SOLiD: cfg.knn nearest R-SOLiDs, kept when cosine similarity >= cfg.min_similarity.
// Returns nothing while the database holds no more than cfg.knn keyframes (as before).
std::unique_ptr<RetrievalDatabase> makeSolidDatabase(const solid::Config& cfg);

struct InlierRetrievalConfig
{
    int num_candidates = 30;     // at most this many candidates per query
    float min_score = 0.30f;     // BEAM score threshold (the merge server's InLiER affinity threshold)
    int min_shared_bins = 4;     // BEAM (the exploration framework's beam/min_shared_bins)
    int min_shared_az_cols = 3;  // BEAM (the exploration framework's beam/min_shared_az_cols)
};

// Throws std::runtime_error when the library was built without SKID_WITH_INLIER.
std::unique_ptr<RetrievalDatabase> makeInlierDatabase(const InlierRetrievalConfig& cfg);

bool inlierAvailable();  // built with SKID_WITH_INLIER

}  // namespace skid_slam
