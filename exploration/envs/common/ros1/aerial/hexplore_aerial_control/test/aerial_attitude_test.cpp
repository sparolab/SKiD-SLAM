#include <gtest/gtest.h>
#include <hexplore_aerial_control/attitude_control.h>
#include <cmath>
using Vec=ignition::math::Vector3d;
using Quat=ignition::math::Quaterniond;
using Mat=ignition::math::Matrix3d;
TEST(AerialAttitude, TiltCorrectionRotatesWithHeading) {
  const Mat inertia(.04856,0,-.03168,0,.126,0,-.03168,0,.12764);
  for(double yaw:{0.,M_PI/2,-M_PI/2,M_PI,-2.825}) {
    for(auto tilt:{Vec(.1,0,0),Vec(0,.1,0),Vec(-.1,.1,0)}) {
      Quat q(tilt.X(),tilt.Y(),yaw);
      const auto torque=hexplore_aerial_control::levelTorque(q,Vec::Zero,inertia,0,0);
      const auto up=q.RotateVector(Vec(0,0,1));
      EXPECT_GT(torque.Dot(up.Cross(Vec(0,0,1))),0) << yaw;
      Quat heading(0,0,yaw);
      const auto reference=hexplore_aerial_control::levelTorque(Quat(tilt.X(),tilt.Y(),0),Vec::Zero,inertia,0,0);
      EXPECT_LT((torque-heading.RotateVector(reference)).Length(),1e-10);
    }
  }
}
TEST(AerialAttitude, YawFeedforwardCancelsCompositeInertiaCoupling) {
  const Mat body(.04856,0,-.03168,0,.126,0,-.03168,0,.12764);
  for(double yaw:{0.,M_PI/2,-M_PI/2,M_PI}) {
    Quat q(0,0,yaw);const Mat r(q);const Mat world=r*body*r.Transposed();
    Vec omega(0,0,.3);
    const auto torque=hexplore_aerial_control::levelTorque(q,omega,world,.3,.2);
    const auto angular_acceleration=world.Inverse()*(torque-omega.Cross(world*omega));
    EXPECT_LT((angular_acceleration-Vec(0,0,.2)).Length(),1e-10);
  }
}
int main(int argc,char**argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
