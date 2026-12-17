// Descriptor, retrieval and registration interfaces. InLiER tests are compiled only into builds with
// SKID_WITH_INLIER (none is skipped at run time).
#include <gtest/gtest.h>

#include <solid/database.hpp>
#include <solid/extractor.hpp>

#include "pair_runner.hpp"
#include "skid_slam/core/registration.hpp"
#include "skid_slam/replay/kfdump.hpp"
#include "skid_slam/core/retrieval.hpp"

namespace {

std::vector<Eigen::Vector3f> points(const synthetic::Cloud& c)
{
    std::vector<Eigen::Vector3f> p;
    for (const auto& q : c.points) p.emplace_back(q.x, q.y, q.z);
    return p;
}

synthetic::Cloud::Ptr moved(const synthetic::Cloud& c, const Eigen::Isometry3f& T)
{
    synthetic::Cloud::Ptr out(new synthetic::Cloud());
    for (auto q : c.points) {
        const Eigen::Vector3f p = T * Eigen::Vector3f(q.x, q.y, q.z);
        q.x = p.x(); q.y = p.y(); q.z = p.z();
        out->push_back(q);
    }
    return out;
}

Eigen::Isometry3f pose(float x, float y, float yaw)
{
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    T.linear() = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3f(x, y, 0);
    return T;
}

float angleOf(const Eigen::Matrix4f& T) { return std::atan2(T(1, 0), T(0, 0)); }

}  // namespace

TEST(Descriptor, ParseAndAssign)
{
    EXPECT_EQ(skid_slam::parseDescriptorType("solid"), skid_slam::DescriptorType::SOLiD);
    EXPECT_EQ(skid_slam::parseDescriptorType("inlier"), skid_slam::DescriptorType::InLiER);
    EXPECT_THROW(skid_slam::parseDescriptorType("scan_context"), std::invalid_argument);
    EXPECT_EQ(skid_slam::toString(skid_slam::DescriptorType::InLiER), "inlier");

    skid_slam::KeyframeDescriptor d;
    d.type = skid_slam::DescriptorType::InLiER;
    d.inlier.tokens = {1, 2, 3};
    solid::Descriptor s;
    s.rsolid = Eigen::VectorXd::Ones(4);
    d = s;  // as the ROS nodes do with an extracted / received SOLiD
    EXPECT_EQ(d.type, skid_slam::DescriptorType::SOLiD);
    EXPECT_TRUE(d.inlier.empty());
    EXPECT_EQ(d.rsolid.size(), 4);
}

TEST(Registration, ParseAndAvailability)
{
    EXPECT_EQ(skid_slam::parseRegistrationType("kiss_gicp"), skid_slam::RegistrationType::KissGicp);
    EXPECT_EQ(skid_slam::parseRegistrationType("commerge"), skid_slam::RegistrationType::Commerge);
    EXPECT_THROW(skid_slam::parseRegistrationType("icp"), std::invalid_argument);
#ifdef SKID_WITH_INLIER
    EXPECT_TRUE(skid_slam::inlierAvailable());
#else
    EXPECT_FALSE(skid_slam::inlierAvailable());
    EXPECT_THROW(skid_slam::makeInlierDatabase({}), std::runtime_error);
    EXPECT_THROW(skid_slam::encodeInlier({}), std::runtime_error);
#endif
}

TEST(Retrieval, SolidDatabaseMatchesSolidLibrary)
{
    // The SOLiD implementation is solid::Database on L2-normalized R-SOLiDs, silent up to knn keyframes.
    synthetic::Pair pair;
    solid::Config cfg;
    cfg.knn = 5;
    cfg.min_similarity = 0.5;
    solid::Extractor extractor(cfg);
    auto db = skid_slam::makeSolidDatabase(cfg);
    solid::Database ref(cfg);
    std::vector<skid_slam::KeyframeDescriptor> descs;
    for (int k = 0; k < 12; ++k) {
        skid_slam::KeyframeDescriptor d = extractor.extract(points(*synthetic::scan(pair.world_points, pair.worldPose(0, k))));
        solid::Descriptor n = d;
        n.rsolid /= n.rsolid.norm();
        EXPECT_EQ(db->query(d).empty(), (int)db->size() <= cfg.knn);
        db->add(k, d);
        ref.add(k, n);
        descs.push_back(d);
    }
    EXPECT_EQ(db->type(), skid_slam::DescriptorType::SOLiD);
    solid::Descriptor q = descs[4];
    q.rsolid /= q.rsolid.norm();
    const auto expected = ref.query(q);
    const auto got = db->query(descs[4]);
    ASSERT_EQ(got.size(), expected.size());
    ASSERT_FALSE(got.empty());
    EXPECT_EQ(got[0].id, 4);
    for (size_t i = 0; i < got.size(); ++i) {
        EXPECT_EQ(got[i].id, (int)expected[i].id);
        EXPECT_FLOAT_EQ(got[i].score, (float)expected[i].score);
        EXPECT_LE(got[i].yaw_rad, (float)M_PI);
    }
}

TEST(Registration, KissGicpRecoversOffset)
{
    synthetic::Pair pair;
    const auto target = synthetic::scan(pair.world_points, pair.worldPose(0, 10));
    const Eigen::Isometry3f T = pose(0.8f, -0.5f, 0.15f);  // target <- source
    auto source = moved(*target, T.inverse());
    auto reg = skid_slam::makeKissGicpRegistration(skid_slam::KissGicpConfig());
    EXPECT_EQ(reg->type(), skid_slam::RegistrationType::KissGicp);
    const auto r = reg->align(source, synthetic::Cloud::Ptr(new synthetic::Cloud(*target)));
    EXPECT_TRUE(r.accepted) << r.reason << " fitness " << r.fitness;
    EXPECT_NEAR(r.correction(0, 3), 0.8f, 0.05f);
    EXPECT_NEAR(r.correction(1, 3), -0.5f, 0.05f);
    EXPECT_NEAR(angleOf(r.correction), 0.15f, 0.01f);
}

#ifdef SKID_WITH_INLIER
TEST(Inlier, EncodeLikeHexploreAdapter)
{
    synthetic::Pair pair;
    const auto d = skid_slam::encodeInlier(points(*synthetic::scan(pair.world_points, pair.worldPose(0, 5))), 0.5);
    ASSERT_FALSE(d.tokens.empty());
    EXPECT_EQ(d.keypoints.rows(), (long)d.tokens.size());
    // level ground 1 m below the sensor: the ground transform keeps the vertical
    EXPECT_NEAR(d.T_ground(2, 2), 1.0, 0.01);
    EXPECT_THROW(skid_slam::encodeInlier({}, 0.0), std::invalid_argument);
}

TEST(Inlier, DatabaseRetrievesSamePlaceAndYaw)
{
    synthetic::Pair pair;
    skid_slam::InlierRetrievalConfig cfg;
    cfg.num_candidates = 5;
    auto db = skid_slam::makeInlierDatabase(cfg);
    EXPECT_EQ(db->type(), skid_slam::DescriptorType::InLiER);
    auto encode = [&](const Eigen::Isometry3f& T) {
        skid_slam::KeyframeDescriptor d;
        d.type = skid_slam::DescriptorType::InLiER;
        d.inlier = skid_slam::encodeInlier(points(*synthetic::scan(pair.world_points, T)));
        return d;
    };
    for (int k = 0; k < 20; k += 2)
        db->add(k, encode(pair.worldPose(0, k)));
    EXPECT_EQ(db->size(), 10u);

    // a SOLiD keyframe is not an InLiER one
    skid_slam::KeyframeDescriptor solid_only;
    EXPECT_THROW(db->add(99, solid_only), std::invalid_argument);
    EXPECT_TRUE(db->query(solid_only).empty());

    // same place, sensor turned by +0.5 rad
    const float turn = 0.5f;
    const Eigen::Isometry3f T_q = pair.worldPose(0, 10) * pose(0, 0, turn);
    const auto q = encode(T_q);
    const auto got = db->query(q);
    ASSERT_FALSE(got.empty());
    EXPECT_EQ(got[0].id, 10);
    EXPECT_GE(got[0].score, cfg.min_score);
    for (size_t i = 1; i < got.size(); ++i) EXPECT_LE(got[i].score, got[i - 1].score);

    // eligibility: keyframe 10 excluded
    const auto other = db->query(q, [](int id) { return id != 10; });
    for (const auto& c : other) EXPECT_NE(c.id, 10);

    // yaw follows SOLiD's convention (the sign MapFusion's initial guess expects)
    solid::Config scfg;
    solid::Extractor extractor(scfg);
    solid::Database sdb(scfg);
    auto norm = [](solid::Descriptor d) { d.rsolid /= d.rsolid.norm(); return d; };
    sdb.add(10, norm(extractor.extract(points(*synthetic::scan(pair.world_points, pair.worldPose(0, 10))))));
    const auto s = sdb.query(norm(extractor.extract(points(*synthetic::scan(pair.world_points, T_q)))));
    ASSERT_FALSE(s.empty());
    const float solid_yaw = std::remainder((float)s[0].yaw_rad, 2 * (float)M_PI);
    EXPECT_NEAR(std::abs(solid_yaw), turn, 0.15f);
    EXPECT_NEAR(got[0].yaw_rad, solid_yaw, 0.15f);
}
#endif

TEST(Commerge, AcceptsTrueOverlapWithChecks)
{
    synthetic::Pair pair;
    const auto target = synthetic::scan(pair.world_points, pair.worldPose(0, 10));
    const Eigen::Isometry3f T = pose(1.5f, 0.7f, -0.4f);
    auto source = moved(*target, T.inverse());
    auto reg = skid_slam::makeCommergeRegistration(skid_slam::CommergeRegistrationConfig());
    EXPECT_EQ(reg->type(), skid_slam::RegistrationType::Commerge);
    const auto r = reg->align(source, synthetic::Cloud::Ptr(new synthetic::Cloud(*target)));
    EXPECT_TRUE(r.accepted) << r.reason;
    EXPECT_NEAR(r.correction(0, 3), 1.5f, 0.05f);
    EXPECT_NEAR(r.correction(1, 3), 0.7f, 0.05f);
    EXPECT_NEAR(angleOf(r.correction), -0.4f, 0.01f);
    EXPECT_GE(r.kiss_inliers, 10);
    EXPECT_GE(r.forward_gicp_inliers, 100);
    EXPECT_GE(r.reverse_gicp_inliers, 100);
    EXPECT_LE(r.inverse_translation_error_m, 0.5);
    EXPECT_LE(r.inverse_rotation_error_rad, 0.1);
    EXPECT_GT(r.fitness, 0.0f);
    EXPECT_LE(r.fitness, 1.5f);
}

TEST(Commerge, RejectsTooFewPoints)
{
    synthetic::Cloud::Ptr small(new synthetic::Cloud());
    for (int i = 0; i < 50; ++i) {
        pcl::PointXYZI p;
        p.x = i; p.y = 0; p.z = 0; p.intensity = 0;
        small->push_back(p);
    }
    auto reg = skid_slam::makeCommergeRegistration(skid_slam::CommergeRegistrationConfig());
    const auto r = reg->align(small, synthetic::Cloud::Ptr(new synthetic::Cloud(*small)));
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, "insufficient_assembled_points");
}

TEST(Commerge, RejectsDifferentPlaces)
{
    synthetic::Pair pair;
    // two places of the same world 90 m apart (x -19.5 and 70.5; scans reach 40 m): no common structure, only the
    // flat ground and the walls' direction. (Places 36 m apart, as this test had before, share 40 m of the road: they
    // register correctly, to 3 mm of the true transform, and were accepted rightly.)
    const auto target = synthetic::scan(pair.world_points, synthetic::roadPose(-19.5f));
    const auto source = synthetic::scan(pair.world_points, synthetic::roadPose(70.5f));
    skid_slam::CommergeRegistrationConfig cfg;
    auto reg = skid_slam::makeCommergeRegistration(cfg);
    const auto r = reg->align(source, target);
    EXPECT_FALSE(r.accepted) << "fitness " << r.fitness << " inverse " << r.inverse_translation_error_m;
    EXPECT_FALSE(r.reason.empty());
}

// Real scans (anchor_run_dNyG2D, cut by tools/replay/extract_test_scans.py; poses = GT-placed world poses): robot1
// and robot2 at one place are accepted at the GT transform, three pairs > 50 m apart are rejected.
TEST(Commerge, RealScansSamePlaceAcceptedSeparatePlacesRejected)
{
    const auto dump = skid_slam::replay::readKfdump(std::string(SKID_TEST_DATA_DIR) + "/dnyg2d_scans.kfdump");
    ASSERT_FALSE(dump.truncated);
    ASSERT_EQ(dump.records.size(), 8u);
    auto cloud = [](const skid_slam::replay::KfdumpRecord& k) {
        synthetic::Cloud::Ptr c(new synthetic::Cloud());
        for (const auto& p : k.points) {
            pcl::PointXYZI q;
            q.x = p.x(); q.y = p.y(); q.z = p.z(); q.intensity = 0;
            c->push_back(q);
        }
        return c;
    };
    auto reg = skid_slam::makeCommergeRegistration(skid_slam::CommergeRegistrationConfig());
    for (size_t i = 0; i < dump.records.size(); i += 2) {
        const auto& a = dump.records[i];
        const auto& b = dump.records[i + 1];
        const double apart = (a.T_local_sensor.topRightCorner<3, 1>() - b.T_local_sensor.topRightCorner<3, 1>()).head<2>().norm();
        const auto r = reg->align(cloud(b), cloud(a));  // b's scan into a's frame
        if (i == 0) {
            ASSERT_LT(apart, 1.5);
            EXPECT_TRUE(r.accepted) << r.reason;
            const Eigen::Matrix4d truth = a.T_local_sensor.inverse() * b.T_local_sensor;
            const Eigen::Matrix4d D = truth.inverse() * r.correction.cast<double>();
            EXPECT_LT((D.topRightCorner<2, 1>().norm()), 1.0) << "vs GT (LIO drift included)";
        } else {
            ASSERT_GT(apart, 50.0);
            EXPECT_FALSE(r.accepted) << "pair " << i / 2 << " " << apart << " m apart: fitness " << r.fitness
                                     << " inverse " << r.inverse_translation_error_m;
            EXPECT_FALSE(r.reason.empty());
        }
    }
}

#ifdef SKID_WITH_INLIER
TEST(MapFusion, InlierAndCommergeAlignRobot1)
{
    synthetic::Pair pair;
    synthetic::Transcript t;
    auto cfg = synthetic::baseConfig("jackal1", synthetic::tempDir("inlier_commerge"));
    cfg.descriptor = "inlier";
    cfg.registration = "commerge";
    skid_slam::MapFusion fusion(cfg, synthetic::recordInto(t));
    synthetic::run(pair, fusion, 1, [](int other) { return other == 0; });
    ASSERT_GT(t.verified, 1) << t.text.str();
    ASSERT_TRUE(t.has_map);
    float x, y, z, roll, pitch, yaw;
    synthetic::toXYZRPY(pair.T_w_o1, x, y, z, roll, pitch, yaw);
    EXPECT_NEAR(t.last_map.x, x, 0.2);
    EXPECT_NEAR(t.last_map.y, y, 0.2);
    EXPECT_NEAR(t.last_map.yaw, yaw, 0.02);
}
#endif
