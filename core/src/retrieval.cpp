#include "skid_slam/core/descriptor.hpp"
#include "skid_slam/core/retrieval.hpp"

#include <solid/database.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#ifdef SKID_WITH_INLIER
#include <inlier_core/config.hpp>
#include <inlier_core/encoder.hpp>
#include <inlier_core/matcher.hpp>
#endif

namespace skid_slam {

DescriptorType parseDescriptorType(const std::string& name)
{
    if (name == "solid")
        return DescriptorType::SOLiD;
    if (name == "inlier")
        return DescriptorType::InLiER;
    throw std::invalid_argument("descriptor must be solid or inlier, not '" + name + "'");
}

std::string toString(DescriptorType type)
{
    return type == DescriptorType::SOLiD ? "solid" : "inlier";
}

bool inlierAvailable()
{
#ifdef SKID_WITH_INLIER
    return true;
#else
    return false;
#endif
}

namespace {

// ---------------------------------------------------------------------------------------------------------------
// SOLiD: the retrieval MapFusion had before, unchanged.
class SolidDatabase : public RetrievalDatabase
{
public:
    explicit SolidDatabase(const solid::Config& cfg) : cfg_(cfg), db_(cfg) {}

    DescriptorType type() const override { return DescriptorType::SOLiD; }

    void add(int id, const KeyframeDescriptor& d) override
    {
        db_.add(id, normalized(d));
    }

    std::vector<RetrievalCandidate> query(const KeyframeDescriptor& d, const Eligible&) const override
    {
        std::vector<RetrievalCandidate> out;
        if (cfg_.knn >= (int)db_.size())
            return out;  // not enough candidates yet
        // candidates are sorted by similarity and already gated by min_similarity
        for (const auto& c : db_.query(normalized(d))) {
            float yaw = c.yaw_rad;
            if (yaw > M_PI)
                yaw -= 2 * M_PI;
            out.push_back({(int)c.id, (float)c.score, yaw});
        }
        return out;
    }

    size_t size() const override { return db_.size(); }

private:
    // R-SOLiD is L2-normalized so the KD-tree distance is monotonic in cosine similarity.
    static solid::Descriptor normalized(const solid::Descriptor& d)
    {
        solid::Descriptor out = d;
        double norm = out.rsolid.norm();
        if (norm != 0)
            out.rsolid /= norm;
        return out;
    }

    solid::Config cfg_;
    solid::Database db_;
};

#ifdef SKID_WITH_INLIER
// ---------------------------------------------------------------------------------------------------------------
// InLiER: BEAM score of the query tokens against every eligible stored keyframe (the exploration framework's
// official_commerge_server inlierAffinity(): default InLiERConfig grid, score_threshold off, negative scores
// clamped to 0), then min_score and num_candidates.
class InlierDatabase : public RetrievalDatabase
{
public:
    explicit InlierDatabase(const InlierRetrievalConfig& cfg) : cfg_(cfg), matcher_(inlier::InLiERConfig()) {}

    DescriptorType type() const override { return DescriptorType::InLiER; }

    void add(int id, const KeyframeDescriptor& d) override
    {
        if (d.type != DescriptorType::InLiER)
            throw std::invalid_argument("InLiER database: keyframe without InLiER descriptor");
        matcher_.Add(id, d.inlier.tokens);
        matcher_.Finalize();
        ids_.push_back(id);
    }

    std::vector<RetrievalCandidate> query(const KeyframeDescriptor& d, const Eligible& eligible) const override
    {
        std::vector<RetrievalCandidate> out;
        if (d.type != DescriptorType::InLiER || d.inlier.tokens.empty())
            return out;
        std::vector<int64_t> candidates;
        for (int id : ids_)
            if (!eligible || eligible(id))
                candidates.push_back(id);
        if (candidates.empty())
            return out;

        inlier::BEAMScoreConfig beam;
        beam.min_shared_bins = cfg_.min_shared_bins;
        beam.min_shared_az_cols = cfg_.min_shared_az_cols;
        beam.score_threshold = -1e9;
        const auto r = matcher_.BeamScore(d.inlier.tokens, candidates, beam, (int)candidates.size(), -1.0);
        for (size_t k = 0; k < r.ids.size(); ++k) {
            const float score = (float)std::max(0.0, r.scores[k]);
            if (score < cfg_.min_score)
                continue;
            float yaw = (float)std::remainder(r.yaw_estimates[k], 2 * M_PI);
            out.push_back({(int)r.ids[k], score, yaw});
        }
        std::stable_sort(out.begin(), out.end(),
                         [](const RetrievalCandidate& a, const RetrievalCandidate& b) { return a.score > b.score; });
        if ((int)out.size() > cfg_.num_candidates)
            out.resize(cfg_.num_candidates);
        return out;
    }

    size_t size() const override { return ids_.size(); }

private:
    InlierRetrievalConfig cfg_;
    mutable inlier::Matcher matcher_;
    std::vector<int> ids_;
};
#endif

}  // namespace

std::unique_ptr<RetrievalDatabase> makeSolidDatabase(const solid::Config& cfg)
{
    return std::make_unique<SolidDatabase>(cfg);
}

std::unique_ptr<RetrievalDatabase> makeInlierDatabase(const InlierRetrievalConfig& cfg)
{
#ifdef SKID_WITH_INLIER
    return std::make_unique<InlierDatabase>(cfg);
#else
    (void)cfg;
    throw std::runtime_error("skid_core was built without InLiER (SKID_WITH_INLIER=OFF)");
#endif
}

InlierDescriptor encodeInlier(const std::vector<Eigen::Vector3f>& points, double voxel_size)
{
#ifdef SKID_WITH_INLIER
    if (!(voxel_size > 0))
        throw std::invalid_argument("InLiER voxel size must be > 0");
    // One point per voxel (the first), in input order so the result is deterministic.
    std::unordered_map<std::uint64_t, char> seen;
    seen.reserve(points.size());
    std::vector<Eigen::Vector3d> kept;
    kept.reserve(points.size());
    for (const auto& q : points) {
        const Eigen::Vector3d p = q.cast<double>();
        if (!p.allFinite())
            continue;
        const Eigen::Vector3i c = (p / voxel_size).array().floor().cast<int>();
        const std::uint64_t key = (std::uint64_t(std::uint32_t(c.x() + (1 << 20))) << 42)
                                  | (std::uint64_t(std::uint32_t(c.y() + (1 << 20))) << 21)
                                  | std::uint64_t(std::uint32_t(c.z() + (1 << 20)));
        if (seen.emplace(key, 0).second)
            kept.push_back(p);
    }
    inlier::Encoder::PointMatrix P(kept.size(), 3);
    for (size_t i = 0; i < kept.size(); ++i)
        P.row(i) = kept[i].transpose();

    const inlier::Encoder encoder{inlier::InLiERConfig()};
    const auto encoded = encoder.Encode(P);
    InlierDescriptor out;
    out.tokens = encoded.second.token_id;
    out.keypoints = encoded.first.p;
    out.T_ground = encoded.first.T_ground;
    return out;
#else
    (void)points, (void)voxel_size;
    throw std::runtime_error("skid_core was built without InLiER (SKID_WITH_INLIER=OFF)");
#endif
}

}  // namespace skid_slam
