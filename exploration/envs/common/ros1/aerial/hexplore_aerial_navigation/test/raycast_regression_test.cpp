#include <gtest/gtest.h>
#include <plan_env/raycast.h>
#include <hexplore_aerial_navigation/observed_map.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <random>
#include <set>
#include <tuple>

using Vec = Eigen::Vector3d;
using Cell = std::tuple<int,int,int>;
Cell cellOf(const Vec& p) { return {int(std::floor(p.x())),int(std::floor(p.y())),int(std::floor(p.z()))}; }

// Independent slab intersection with a closed voxel box. Zero-length contact
// at a grid corner is allowed; a voxel wholly outside the actual ray is not.
bool intersects(const Vec& start,const Vec& end,const Vec& cell) {
  double lo=0,hi=1;
  const Vec d=end-start;
  for(int axis=0;axis<3;++axis) {
    if(d[axis]==0) { if(start[axis]<cell[axis]-1e-12||start[axis]>cell[axis]+1+1e-12)return false; }
    else {
      double a=(cell[axis]-start[axis])/d[axis],b=(cell[axis]+1-start[axis])/d[axis];
      if(a>b)std::swap(a,b);
      lo=std::max(lo,a);hi=std::min(hi,b);
      if(lo>hi+1e-12)return false;
    }
  }
  return true;
}

void checkRay(const Vec& start,const Vec& end) {
  RayCaster ray;
  const Eigen::Vector3i first=start.array().floor().cast<int>(),last=end.array().floor().cast<int>();
  const int bound=(last-first).cwiseAbs().sum();
  ASSERT_EQ(ray.setInput(start,end),bound>0);
  std::set<Cell> visited;
  Vec cell;
  int count=0;
  bool stopped=false;
  for(;count<=bound;++count) {
    const bool more=ray.step(cell);
    ASSERT_TRUE(cell.allFinite());
    if(!more){stopped=true;break;}
    ASSERT_TRUE(intersects(start,end,cell)) << start.transpose() << " -> " << end.transpose() << "; cell " << cell.transpose();
    ASSERT_TRUE(visited.insert(cellOf(cell)).second);
  }
  ASSERT_TRUE(stopped);
  ASSERT_TRUE(ray.reachedEnd());
  ASSERT_EQ(count,bound);
  ASSERT_EQ(cellOf(cell),cellOf(end));
  ASSERT_EQ(visited.count(cellOf(end)),0u);

  // Every interval between independent geometric plane crossings must be
  // represented. This catches changing the geometric ray to integer deltas.
  std::vector<double> times{0.,1.};
  for(int axis=0;axis<3;++axis)if(end[axis]!=start[axis]) {
    const int low=std::min(first[axis],last[axis]),high=std::max(first[axis],last[axis]);
    for(int plane=low+1;plane<=high;++plane) {
      const double t=(plane-start[axis])/(end[axis]-start[axis]);
      if(t>0&&t<1)times.push_back(t);
    }
  }
  std::sort(times.begin(),times.end());
  for(size_t i=1;i<times.size();++i) {
    if(times[i]-times[i-1]<1e-12)continue;
    const Cell expected=cellOf(start+(end-start)*(.5*(times[i]+times[i-1])));
    if(expected!=cellOf(end))ASSERT_EQ(visited.count(expected),1u);
  }
}

TEST(AerialRaycast, NegativeEpsilonOriginTerminatesAtMeasuredEndpoint) {
  checkRay(Vec(-2,-2,-1e-16),Vec(-4.3,-3.7,3.4));
  checkRay(Vec(-2.2102265967416899e-18,-2.510493159098439e-20,5.9452442968677133e-13),Vec(-12.994500984154445,-3.3933777160087622e-05,-12.994592796202245));
}
TEST(AerialRaycast, BoundaryTiesAndAllOctantsPreserveActualRay) {
  const double starts[]={-2.,-1.,-1e-16,0.,1e-16,1.,2.};
  const double ends[]={-4.3,-1.,-.2,0.,.2,1.,3.4};
  for(double x:starts)for(double y:starts)for(double z:starts)
    for(int i=0;i<7;++i)checkRay(Vec(x,y,z),Vec(ends[i],ends[(i+2)%7],ends[(i+4)%7]));
  for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z)
    checkRay(Vec::Zero(),Vec(x,y,z)*5.);
}
TEST(AerialRaycast, RandomFiniteSegmentsHaveFiniteCompleteMeasuredTraversal) {
  std::mt19937 generator(20261120);
  std::uniform_real_distribution<double> position(-20.,20.);
  for(int i=0;i<10000;++i)checkRay(Vec(position(generator),position(generator),position(generator)),Vec(position(generator),position(generator),position(generator)));
}
TEST(AerialRaycast, InvalidInputsCannotMasqueradeAsCompletedRays) {
  RayCaster ray;Vec cell;
  EXPECT_FALSE(ray.setInput(Vec::Zero(),Vec::Constant(std::numeric_limits<double>::quiet_NaN())));
  EXPECT_FALSE(ray.step(cell));EXPECT_FALSE(ray.reachedEnd());EXPECT_FALSE(cell.allFinite());
  EXPECT_FALSE(ray.setInput(Vec::Zero(),Vec::Constant(1e30)));EXPECT_FALSE(ray.reachedEnd());
  ray.setParams(0,Vec::Zero());EXPECT_FALSE(ray.input(Vec::Zero(),Vec::Ones()));
  EXPECT_FALSE(ray.reachedEnd());
  ray.setParams(.2,Vec::Zero());EXPECT_TRUE(ray.input(Vec::Zero(),Vec(1,1,1)));
}
TEST(AerialRaycast, CapturedCampusRaysAreBoundedWhenProvided) {
  const char* path=std::getenv("HEX_RAY_CAPTURE_PATH");
  if(!path)GTEST_SKIP() << "Optional captured-campus replay path was not provided";
  std::ifstream input(path);ASSERT_TRUE(input.good());
  Vec start,end;size_t count=0;
  while(input>>start.x()>>start.y()>>start.z()>>end.x()>>end.y()>>end.z()) {checkRay(start,end);++count;}
  EXPECT_TRUE(input.eof());EXPECT_GT(count,1000u);
  RecordProperty("captured_rays",std::to_string(count));
}
TEST(AerialObservedMap, NearZeroOriginCannotClearPastFiniteMeasuredRay) {
  hexplore_aerial::ObservedMap map;
  const Vec origin(-.4,-.4,-2e-17),end(-.86,-.74,.68);
  map.integrate(origin,{end},Vec(0,0,2),{1});
  const auto free=map.freePoints();
  EXPECT_LE(free.size(),9u);
  for(const auto& center:free)EXPECT_TRUE(intersects(origin/.2,end/.2,center/.2-Vec::Constant(.5)));
  EXPECT_EQ(map.occupancy(end),hexplore_aerial::ObservedMap::OCCUPIED);
  EXPECT_EQ(map.occupancy(Vec(-1.2,-1.2,1.2)),hexplore_aerial::ObservedMap::UNKNOWN);
}
int main(int argc,char** argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
