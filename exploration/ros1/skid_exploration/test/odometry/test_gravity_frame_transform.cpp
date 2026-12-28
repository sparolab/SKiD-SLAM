#include <cmath>
#include <cstring>
#include <limits>
#include <gtest/gtest.h>
#include <sensor_msgs/PointField.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "skid_exploration/gravity_frame_transform.hpp"

namespace {
using skid_exploration::GravityFrameConfig;
using skid_exploration::GravityFrameTransform;
ros::Time stamp(double t) { ros::Time result; result.fromSec(t); return result; }
GravityFrameConfig config() { GravityFrameConfig c; c.output_frame = "robot1/fastlio_gravity_aligned"; return c; }
struct Input {
  geometry_msgs::Vector3Stamped g;
  nav_msgs::Odometry o;
  sensor_msgs::PointCloud2 c;
  Input() {
    g.header.frame_id = "camera_init"; g.header.stamp = stamp(1);
    g.vector.x = -.275926; g.vector.y = .479671; g.vector.z = -9.79338;
    o.header = g.header; o.child_frame_id = "body";
    o.pose.pose.position.x = 1; o.pose.pose.position.y = 2; o.pose.pose.position.z = 3;
    o.pose.pose.orientation.w = 1;
    o.twist.twist.linear.x = 4; o.twist.twist.angular.y = 5;
    for (int i = 0; i < 36; ++i) { o.pose.covariance[i] = i % 7 == 0 ? i + 1 : .01 * i; o.twist.covariance[i] = .5 * i; }
    c.header = g.header; c.width = 2; c.height = 1; c.point_step = 16; c.row_step = 32; c.is_dense = true;
    for (int i = 0; i < 4; ++i) {
      sensor_msgs::PointField f; f.name = std::array<std::string,4>{{"x","y","z","intensity"}}[i];
      f.offset = 4 * i; f.datatype = sensor_msgs::PointField::FLOAT32; f.count = 1; c.fields.push_back(f);
    }
    const std::array<float,8> data{{1,2,3,42,4,5,6,43}};
    c.data.resize(sizeof(data)); std::memcpy(c.data.data(), data.data(), sizeof(data));
  }
  void time(double t) { g.header.stamp = o.header.stamp = c.header.stamp = stamp(t); }
  bool run(GravityFrameTransform& x, nav_msgs::Odometry& out, sensor_msgs::PointCloud2& cloud, double now=1.1,
           std::array<double,3> receipts={{1.01,1.02,1.03}}) {
    return x.transform(g,o,c,receipts,now,&out,&cloud);
  }
};
tf2::Vector3 point(const sensor_msgs::PointCloud2& c, std::size_t i) {
  std::array<float,3> p; std::memcpy(p.data(),c.data.data()+i*c.point_step,12); return {p[0],p[1],p[2]};
}
void near(const tf2::Vector3& a,const tf2::Vector3& b,double tol=1e-6) {
  EXPECT_NEAR(a.x(),b.x(),tol); EXPECT_NEAR(a.y(),b.y(),tol); EXPECT_NEAR(a.z(),b.z(),tol);
}
TEST(GravityFrame, ActualSavedGravityMapsToNegativeZ) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));
  const tf2::Vector3 g(in.g.vector.x,in.g.vector.y,in.g.vector.z);
  near(tf2::Matrix3x3(x.rotation())*g,{0,0,-g.length()},1e-10);
  EXPECT_DOUBLE_EQ(x.latchStamp(),1); EXPECT_TRUE(x.ready()); EXPECT_FALSE(x.failed());
}
TEST(GravityFrame, PoseCloudCoherenceAndMetadataPreserved) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));
  near(point(c,0),{o.pose.pose.position.x,o.pose.pose.position.y,o.pose.pose.position.z});
  near(point(c,1)-point(c,0),tf2::Matrix3x3(x.rotation())*tf2::Vector3(3,3,3));
  EXPECT_NEAR((point(c,1)-point(c,0)).length(),std::sqrt(27),1e-6);
  EXPECT_EQ(c.header.stamp,in.c.header.stamp); EXPECT_EQ(c.header.frame_id,config().output_frame);
  EXPECT_EQ(c.width,in.c.width); EXPECT_EQ(c.fields,in.c.fields); EXPECT_EQ(c.point_step,in.c.point_step);
  EXPECT_EQ(std::memcmp(c.data.data()+12,in.c.data.data()+12,4),0);
  EXPECT_EQ(std::memcmp(c.data.data()+28,in.c.data.data()+28,4),0);
  EXPECT_EQ(o.child_frame_id,"body");
}
TEST(GravityFrame, ChildTwistAndCovarianceUnchanged) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c)); EXPECT_EQ(o.twist,in.o.twist);
}
TEST(GravityFrame, PoseCovarianceRotatesBothBlocksAndCrossTerms) {
  Input in; in.g.vector.x=0; in.g.vector.y=-9.8; in.g.vector.z=0;
  GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c; ASSERT_TRUE(in.run(x,o,c));
  // Rotation about X by +90 degrees maps -Y gravity to -Z.
  EXPECT_NEAR(o.pose.covariance[0],in.o.pose.covariance[0],1e-10);
  EXPECT_NEAR(o.pose.covariance[7],in.o.pose.covariance[14],1e-10);
  EXPECT_NEAR(o.pose.covariance[14],in.o.pose.covariance[7],1e-10);
  EXPECT_NEAR(o.pose.covariance[5],in.o.pose.covariance[4],1e-10);
  EXPECT_NEAR(o.pose.covariance[4],-in.o.pose.covariance[5],1e-10);
}
TEST(GravityFrame, FrozenBasisNeverRefitsLaterGravity) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c)); const auto rotation=x.rotation(); const auto cloud=c;
  in.time(1.2); in.g.vector.x=3; in.g.vector.y=-2; in.g.vector.z=-8;
  ASSERT_TRUE(in.run(x,o,c,1.3,{{1.21,1.22,1.23}}));
  EXPECT_EQ(rotation,x.rotation()); EXPECT_EQ(cloud.data,c.data); EXPECT_DOUBLE_EQ(x.latchStamp(),1);
}
TEST(GravityFrame, ExactStampRequiredAndNoPrematureLatch) {
  Input in; in.c.header.stamp=stamp(1.001); GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c)); EXPECT_FALSE(x.ready()); EXPECT_FALSE(x.failed());
}
TEST(GravityFrame, StaleSourceAndReceiptWithholdOutput) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c,1.6)); EXPECT_FALSE(x.ready()); EXPECT_FALSE(x.failed());
  auto cfg=config(); cfg.maximum_source_age_s=2; GravityFrameTransform y(cfg);
  EXPECT_FALSE(in.run(y,o,c,1.6)); EXPECT_FALSE(y.ready());
}
TEST(GravityFrame, FutureSourceOrReceiptFailsClosed) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c,.9)); EXPECT_TRUE(x.failed());
  GravityFrameTransform y(config()); EXPECT_FALSE(in.run(y,o,c,1.1,{{.9,1.02,1.03}})); EXPECT_TRUE(y.failed());
}
TEST(GravityFrame, InvalidGravityCannotLatch) {
  for (double value : {0.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),1e308}) {
    Input in; in.g.vector.x=value; in.g.vector.y=in.g.vector.z=0;
    GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
    EXPECT_FALSE(in.run(x,o,c)); EXPECT_TRUE(x.failed()); EXPECT_FALSE(x.ready());
  }
}
TEST(GravityFrame, InvalidFrameAndChildAreTerminal) {
  Input in; in.o.child_frame_id="other"; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c)); EXPECT_TRUE(x.failed());
  in.o.child_frame_id="body"; EXPECT_FALSE(in.run(x,o,c));
  GravityFrameTransform y(config()); in.c.header.frame_id="map"; EXPECT_FALSE(in.run(y,o,c)); EXPECT_TRUE(y.failed());
}
TEST(GravityFrame, HeaderSequenceAndTimestampRegressionRequireExplicitRestart) {
  GravityFrameTransform x(config()); std_msgs::Header h; h.frame_id="camera_init";h.stamp=stamp(2);h.seq=10;
  ASSERT_TRUE(x.observeHeader(0,h));h.stamp=stamp(2.2);h.seq=0;
  EXPECT_FALSE(x.observeHeader(0,h));EXPECT_TRUE(x.failed());
  GravityFrameTransform y(config());h.seq=1;ASSERT_TRUE(y.observeHeader(1,h));h.stamp=stamp(2);
  EXPECT_FALSE(y.observeHeader(1,h));EXPECT_TRUE(y.failed());
}
TEST(GravityFrame, BadCloudTypeAndNonfiniteXYZCannotPublish) {
  Input in; in.c.fields[0].datatype=sensor_msgs::PointField::FLOAT64;
  GravityFrameTransform x(config());nav_msgs::Odometry o;sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c));EXPECT_TRUE(x.failed());
  Input good;float bad=std::numeric_limits<float>::quiet_NaN();std::memcpy(good.c.data.data(),&bad,4);
  GravityFrameTransform y(config());EXPECT_FALSE(good.run(y,o,c));EXPECT_TRUE(y.failed());
}
TEST(GravityFrame, InvalidQuaternionCannotPublish) {
  Input in;in.o.pose.pose.orientation.w=0;GravityFrameTransform x(config());nav_msgs::Odometry o;sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c));EXPECT_TRUE(x.failed());
}
TEST(GravityFrame, DuplicateTripleIsNotNewProgress) {
  Input in;GravityFrameTransform x(config());nav_msgs::Odometry o;sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));EXPECT_FALSE(in.run(x,o,c));EXPECT_FALSE(x.failed());
}
TEST(GravityFrame, OverlappingCloudFieldsRejected) {
  Input in;in.c.fields[1].offset=2;GravityFrameTransform x(config());nav_msgs::Odometry o;sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c));EXPECT_TRUE(x.failed());
}
TEST(GravityFrame, TransformedFloatOverflowRejected) {
  Input in;in.g.vector.x=0;in.g.vector.y=-1;in.g.vector.z=-1;
  const std::array<float,3> large{{0,3e38f,3e38f}};std::memcpy(in.c.data.data(),large.data(),12);
  GravityFrameTransform x(config());nav_msgs::Odometry o;sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c));EXPECT_TRUE(x.failed());
}
}  // namespace

// SKID_GRAVITY_LATCH_FIX: a recorded run latched for ever at 144 s on a receipt one /clock tick (1 ms) earlier than
// the source stamp (the adapter's /clock lagging under load).
GravityFrameConfig fixed() { GravityFrameConfig c = config(); c.future_tolerance_s = .05; c.future_reset_triples = 10; return c; }
TEST(GravityFrameLatchFix, DefaultStillLatchesForEverOnOneClockTick) {
  Input in; GravityFrameTransform x(config()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_FALSE(in.run(x,o,c,1.1,{{1.01,.999,1.03}}));           // receipt 1 ms before the stamp
  EXPECT_TRUE(x.failed()); EXPECT_FALSE(x.resettableLatch()); EXPECT_EQ(x.reason(),"future_source_or_receipt");
  for (int i = 1; i <= 20; ++i) { in.time(1 + .1 * i); EXPECT_FALSE(in.run(x,o,c,1.1 + .1 * i,{{1.01 + .1 * i,1.02 + .1 * i,1.03 + .1 * i}})); }
  EXPECT_TRUE(x.failed()); EXPECT_EQ(x.resets(),0u);
}
TEST(GravityFrameLatchFix, OneClockTickOfSkewPassesWithTheTolerance) {
  Input in; GravityFrameTransform x(fixed()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_TRUE(in.run(x,o,c,1.1,{{1.01,.999,1.03}}));
  in.time(1.1); EXPECT_TRUE(in.run(x,o,c,1.099,{{1.099,1.099,1.099}}));  // stamp 1 ms ahead of now
  EXPECT_FALSE(x.failed()); EXPECT_EQ(x.latches(),0u);
}
TEST(GravityFrameLatchFix, LargeSkewLatchesThenClearsAfterTenConsistentTriples) {
  Input in; GravityFrameTransform x(fixed()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));
  in.time(1.1); EXPECT_FALSE(in.run(x,o,c,1.15,{{.9,1.12,1.13}}));   // receipt 0.2 s before the stamp
  EXPECT_TRUE(x.failed()); EXPECT_TRUE(x.resettableLatch()); EXPECT_EQ(x.latches(),1u);
  double t = 1.1;
  for (int i = 1; i <= 9; ++i) {                                     // nine good triples: still FAILED, dropped
    t += .1; in.time(t); EXPECT_FALSE(in.run(x,o,c,t + .05,{{t + .01,t + .02,t + .03}}));
    EXPECT_TRUE(x.failed()); EXPECT_EQ(x.consistentTriples(),i);
  }
  t += .1; in.time(t); EXPECT_TRUE(in.run(x,o,c,t + .05,{{t + .01,t + .02,t + .03}}));   // the tenth clears it
  EXPECT_FALSE(x.failed()); EXPECT_EQ(x.resets(),1u);
  t += .1; in.time(t); EXPECT_TRUE(in.run(x,o,c,t + .05,{{t + .01,t + .02,t + .03}}));
}
TEST(GravityFrameLatchFix, ABadTripleWhileLatchedStartsTheCountAgain) {
  Input in; GravityFrameTransform x(fixed()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));
  double t = 1.1; in.time(t); EXPECT_FALSE(in.run(x,o,c,t,{{t - .2,t,t}}));
  for (int i = 0; i < 5; ++i) { t += .1; in.time(t); in.run(x,o,c,t + .05,{{t,t,t}}); }
  t += .1; in.time(t); EXPECT_FALSE(in.run(x,o,c,t,{{t - .2,t,t}}));
  EXPECT_EQ(x.consistentTriples(),0); EXPECT_TRUE(x.failed());
}
TEST(GravityFrameLatchFix, OtherFailuresStillLatchForEver) {
  Input in; GravityFrameTransform x(fixed()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(in.run(x,o,c));
  in.time(1.1); EXPECT_FALSE(in.run(x,o,c,1.15,{{.9,1.12,1.13}}));
  in.time(1.2); in.c.header.frame_id = "wrong"; EXPECT_FALSE(in.run(x,o,c,1.25,{{1.21,1.22,1.23}}));
  EXPECT_FALSE(x.resettableLatch()); EXPECT_EQ(x.latches(),2u); in.c.header.frame_id = "camera_init";
  for (int i = 0; i < 20; ++i) { double t = 1.3 + .1 * i; in.time(t); EXPECT_FALSE(in.run(x,o,c,t + .05,{{t,t,t}})); }
  EXPECT_TRUE(x.failed());
}

// Estimated odometry (SKID_LIO_BACKEND=fastlio|kissimu): the triple keeps the scan stamp, but gravity and odometry
// reach the adapter 50-120 ms after it (backend time; flXBnP robot1 p99 0.092 s), the registered cloud a few ms later,
// and the adapter's clock may lag one /clock tick behind its receipts under load. Neither setting of
// SKID_GRAVITY_LATCH_FIX may latch on that; an odometry delay past maximum_source_age_s (0.5 s) only withholds.
namespace {
struct Delayed { double odom_delay, cloud_extra, clock_lag; };
// one triple of scan stamp t: receipts {gravity, odometry, cloud}, adapter now
bool delayed(Input& in, GravityFrameTransform& x, double t, const Delayed& d, nav_msgs::Odometry& o,
             sensor_msgs::PointCloud2& c) {
  in.time(t);
  const double g = t + d.odom_delay, od = g + 1e-4, cl = od + d.cloud_extra;
  return in.run(x, o, c, cl - d.clock_lag, {{g, od, cl}});
}
// deterministic jitter in [lo, hi]
double jitter(int k, double lo, double hi) { return lo + (hi - lo) * ((k * 7919) % 101) / 100.0; }
}  // namespace
class EstimatedOdometryDelay : public ::testing::TestWithParam<bool> {
 protected:
  GravityFrameConfig cfg() const { return GetParam() ? fixed() : config(); }
};
TEST_P(EstimatedOdometryDelay, DelayedTriplesNeverLatch) {
  Input in; GravityFrameTransform x(cfg()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  int published = 0;
  for (int k = 0; k < 600; ++k) {                     // 60 s of 10 Hz scans
    const double t = 10 + .1 * k;
    published += delayed(in, x, t, {jitter(k, .05, .12), jitter(k + 3, .001, .01), 0}, o, c);
    EXPECT_NEAR(o.header.stamp.toSec(), t, 1e-9);
  }
  EXPECT_EQ(published, 600); EXPECT_FALSE(x.failed()); EXPECT_EQ(x.latches(), 0u);
  EXPECT_DOUBLE_EQ(x.latchStamp(), 10);
}
TEST_P(EstimatedOdometryDelay, OneClockTickLagBehindTheCloudReceipt) {
  // the adapter's now 1 ms behind its own cloud receipt (8KKwCo-type /clock lag): with the fix this is equal time;
  // without it the first such triple latches for ever, as with GT odometry (so run 12 keeps the fix on)
  Input in; GravityFrameTransform x(cfg()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  int published = 0;
  for (int k = 0; k < 100; ++k) published += delayed(in, x, 10 + .1 * k, {.08, .0005, .001}, o, c);
  if (GetParam()) {
    EXPECT_EQ(published, 100); EXPECT_FALSE(x.failed()); EXPECT_EQ(x.latches(), 0u);
  } else {
    EXPECT_EQ(published, 0); EXPECT_TRUE(x.failed()); EXPECT_EQ(x.reason(), "future_source_or_receipt");
  }
}
TEST_P(EstimatedOdometryDelay, DelayPastTheSourceAgeOnlyWithholds) {
  Input in; GravityFrameTransform x(cfg()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  ASSERT_TRUE(delayed(in, x, 10, {.1, .005, 0}, o, c));
  EXPECT_TRUE(delayed(in, x, 10.1, {.45, .005, 0}, o, c));        // 0.455 s: still inside 0.5 s
  EXPECT_FALSE(delayed(in, x, 10.2, {.6, .005, 0}, o, c));        // a 0.6 s stall of the backend
  EXPECT_EQ(x.reason(), "stale_exact_source_triple"); EXPECT_FALSE(x.failed());
  EXPECT_TRUE(delayed(in, x, 10.3, {.07, .005, 0}, o, c));        // caught up: published again, same basis
  EXPECT_EQ(x.latches(), 0u); EXPECT_DOUBLE_EQ(x.latchStamp(), 10);
}
TEST_P(EstimatedOdometryDelay, FirstTripleAfterTheGravityHoldLatchesTheBasis) {
  // lio_odom_adapter holds odometry until 200 still IMU samples fix gravity: the first triple the gravity adapter
  // sees may be seconds after the first scan; the basis latches on it.
  Input in; GravityFrameTransform x(cfg()); nav_msgs::Odometry o; sensor_msgs::PointCloud2 c;
  EXPECT_TRUE(delayed(in, x, 13.7, {.09, .004, 0}, o, c));
  EXPECT_DOUBLE_EQ(x.latchStamp(), 13.7); EXPECT_TRUE(x.ready());
}
INSTANTIATE_TEST_CASE_P(LatchFix, EstimatedOdometryDelay, ::testing::Values(false, true),
                        [](const ::testing::TestParamInfo<bool>& i) { return i.param ? std::string("on") : std::string("off"); });

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
