// InLiER's ground height measured from the robot's own scans (inlier/ground_plane measured, SKID_INLIER_GROUND=measured;
// outputs/night_20261218/MEASURED_GROUND_PLAN.md). No ROS: the adapter and the offline re-encoding of a keyframe dump
// (core/tools/replay kfdump_reground) share it.
//
// Why: InLiER's keypoints are centroids in 2 m height slices counted from each robot's own ground plane, so an
// inter-robot transform inherits the difference of the two robots' ground errors (configured heights: Scout 0.03 m
// low, ANYmal 0.13 m high, drone level_scan 0.16-0.31 m high on the Campus runs).
//
// Per keyframe (its voxelised points in the sensor frame and the sensor pose in the gravity-level local map):
//   grid     1 m cells in the local map, each keyframe adding the 10th percentile of its points' z per cell (>= 2
//            points); a cell's height = the median of its entries seen within 120 s. Entries are kept for the last
//            60 s or 30 m of path, whichever reaches further back, and always for cells within 15 m of the robot.
//   fit      z = a + b dx + c dy over the cells in a ring around the sensor (ground robots 1-8 m; drone from just
//            outside the Mid-360's 37.8 deg blind cone, 0.78 H + 0.5 m, to max(8, 2 H) m, H = its last measured
//            height): 3 Huber rounds (0.1 m), cells > 0.3 m off dropped, refit. A step inside the ring: if >= 5 kept
//            cells lie within 3 m and their median differs from the fit by > 0.15 m, the ground is that median
//            (the side the robot stands on). Gate: >= 8 kept cells in >= 3 quadrants, RMS < 0.10 m, slope < 15 deg.
//   ground robots (constant sensor height): the median of the gated heights, used from 3 s after the first keyframe
//            (the configured height until then and until one is gated).
//   drone    per keyframe: the gated height ("measured" when most kept cells come from this keyframe, else "grid");
//            else the last gated height carried by odometry (h + z_now - z_then) within 10 m horizontally; else the
//            caller's fallback (level_scan, today's behaviour).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace skid_keyframe::ground {

struct MeasuredSetting {
  bool per_keyframe{false};       // true: drone (height measured per keyframe); false: constant platform height
  double configured_height_m{0};  // ground robots: the height before the first measurement
  double cell_m{1.0}, percentile{10}, keep_s{60}, keep_path_m{30}, keep_near_m{15};
  double outlier_m{0.3}, huber_m{0.1}, near_step_m{3}, step_jump_m{0.15};
  int min_cells{8}, min_near_cells{5}, min_quadrants{3};
  double max_rms_m{0.10}, max_slope_deg{15}, max_age_s{120}, carry_max_m{10}, warmup_s{3.0};
  double ring_min_m{1.0}, ring_max_m{8.0};           // ground robots
  double cone_tan{0.78}, cone_margin_m{0.5};         // drone ring: [cone_tan H + margin, max(ring_max, 2 H)]
};

enum class Source { kConfigured, kMeasured, kGrid, kMedian, kCarried, kFallback };
inline const char* name(Source s) {
  switch(s){case Source::kConfigured:return "configured";case Source::kMeasured:return "measured";
    case Source::kGrid:return "grid";case Source::kMedian:return "median";case Source::kCarried:return "carried";
    default:return "fallback";}
}

struct MeasuredResult {
  bool has_height{false};   // false: use the caller's fallback plane
  double height_m{NAN};     // sensor above the ground, along the vertical
  Source source{Source::kFallback};
  std::string why;          // why this keyframe's fit failed its gate (empty: it passed)
};

/// numpy.percentile (linear) of v, q in [0, 100]; v is reordered.
inline double percentile(std::vector<double>& v,double q) {
  std::sort(v.begin(),v.end());
  const double x=(v.size()-1)*q/100.;const std::size_t i=std::size_t(std::floor(x));
  return i+1<v.size()?v[i]+(x-i)*(v[i+1]-v[i]):v[i];
}

class MeasuredGround {
 public:
  explicit MeasuredGround(MeasuredSetting s):s_(s){}
  bool perKeyframe() const {return s_.per_keyframe;}

  /// Points (sensor frame, N x 3) of keyframe `stamp` at sensor pose T (local map) into the grid.
  template<class Points>
  void add(double stamp,const Eigen::Matrix4d& T,const Points& P) {
    ++index_;
    std::map<std::pair<long,long>,std::vector<double>> per;
    for(long i=0;i<long(P.rows());++i) {
      const Eigen::Vector3d q=T.topLeftCorner<3,3>()*P.row(i).transpose().template cast<double>()+T.topRightCorner<3,1>();
      per[{long(std::floor(q.x()/s_.cell_m)),long(std::floor(q.y()/s_.cell_m))}].push_back(q.z());
    }
    for(auto& [k,z]:per)if(z.size()>=2)cells_[k].push_back({stamp,percentile(z,s_.percentile),index_});
    const Eigen::Vector2d p=T.block<2,1>(0,3);
    const double L=path_.empty()?0.:path_.back().L+(p-path_.back().p).norm();
    path_.push_back({stamp,L,p});
    while(path_.size()>1&&L-path_[1].L>s_.keep_path_m)path_.pop_front();   // the first within keep_path_m stays reachable
    double back=stamp;
    for(const auto& e:path_)if(L-e.L<=s_.keep_path_m){back=e.stamp;break;}
    const double keep=std::min(stamp-s_.keep_s,back);
    for(auto it=cells_.begin();it!=cells_.end();) {
      if(std::hypot((it->first.first+.5)*s_.cell_m-p.x(),(it->first.second+.5)*s_.cell_m-p.y())>s_.keep_near_m) {
        auto& v=it->second;v.erase(std::remove_if(v.begin(),v.end(),[&](const Entry& e){return e.stamp<keep;}),v.end());
        if(v.empty()){it=cells_.erase(it);continue;}
      }
      ++it;
    }
    if(first_stamp_<0)first_stamp_=stamp;
  }

  /// The ground under the sensor at keyframe `stamp` (the one add() saw last). fallback_height_m: the drone's ring
  /// size before its first measurement (the level_scan height; ignored when not finite).
  MeasuredResult measure(double stamp,const Eigen::Matrix4d& T,double fallback_height_m=NAN) {
    const Eigen::Vector2d c=T.block<2,1>(0,3);const double zs=T(2,3);
    double r0=s_.ring_min_m,r1=s_.ring_max_m;
    if(s_.per_keyframe) {
      double H=has_last_?last_h_:fallback_height_m;if(!std::isfinite(H))H=0;H=std::max(H,0.);
      r0=s_.cone_tan*H+s_.cone_margin_m;r1=std::max(s_.ring_max_m,2*H);
    }
    std::vector<Eigen::Vector4d> rows;std::vector<bool> fresh;
    for(const auto& [k,es]:cells_) {
      const double x=(k.first+.5)*s_.cell_m,y=(k.second+.5)*s_.cell_m,d=std::hypot(x-c.x(),y-c.y());
      if(d<r0||d>r1)continue;
      std::vector<double> z;bool f=false;
      for(const auto& e:es)if(stamp-e.stamp<=s_.max_age_s){z.push_back(e.z);f=f||e.index==index_;}
      if(z.empty())continue;
      rows.emplace_back(x,y,percentile(z,50),d);fresh.push_back(f);
    }
    MeasuredResult out;bool gated=false;double h=NAN;Source src=Source::kMeasured;
    if(rows.size()<3)out.why="cells<3";
    else {
      const long n=long(rows.size());Eigen::MatrixXd X(n,3);Eigen::VectorXd z(n);
      for(long i=0;i<n;++i){X.row(i)<<1,rows[i].x()-c.x(),rows[i].y()-c.y();z(i)=rows[i].z();}
      Eigen::VectorXd w=Eigen::VectorXd::Ones(n),p;
      for(int it=0;it<3;++it) {
        const Eigen::VectorXd W=w.array().sqrt();
        p=(X.array().colwise()*W.array()).matrix().colPivHouseholderQr().solve((z.array()*W.array()).matrix());
        const Eigen::VectorXd r=(z-X*p).cwiseAbs();
        for(long i=0;i<n;++i)w(i)=r(i)<=s_.huber_m?1.:s_.huber_m/std::max(r(i),1e-9);
      }
      auto inliers=[&]{std::vector<long> k;const Eigen::VectorXd r=(z-X*p).cwiseAbs();for(long i=0;i<n;++i)if(r(i)<=s_.outlier_m)k.push_back(i);return k;};
      std::vector<long> ok=inliers();
      if(ok.size()>=3) {
        Eigen::MatrixXd Xo(ok.size(),3);Eigen::VectorXd zo(ok.size());
        for(std::size_t j=0;j<ok.size();++j){Xo.row(j)=X.row(ok[j]);zo(j)=z(ok[j]);}
        p=Xo.colPivHouseholderQr().solve(zo);ok=inliers();
      }
      double rms=9;
      if(!ok.empty()){double s=0;for(long i:ok){const double e=z(i)-X.row(i).dot(p);s+=e*e;}rms=std::sqrt(s/ok.size());}
      double g=p(0);std::vector<double> near;
      for(long i:ok)if(rows[i].w()<=s_.near_step_m)near.push_back(z(i));
      if(int(near.size())>=s_.min_near_cells){const double m=percentile(near,50);if(std::abs(m-g)>s_.step_jump_m)g=m;}
      bool quad[5]={false,false,false,false,false};
      for(long i:ok)quad[std::clamp(int(std::floor((std::atan2(rows[i].y()-c.y(),rows[i].x()-c.x())+M_PI)/(M_PI/2))),0,4)]=true;
      const int quads=int(quad[0])+quad[1]+quad[2]+quad[3]+quad[4];
      const bool slope_bad=std::hypot(p(1),p(2))>=std::tan(s_.max_slope_deg*M_PI/180);
      for(const auto& [bad,label]:{std::pair<bool,const char*>{int(ok.size())<s_.min_cells,"inliers<8"},
                                   {quads<s_.min_quadrants,"quadrants<3"},{rms>=s_.max_rms_m,"rms>=0.10"},{slope_bad,"slope>=15"}})
        if(bad)out.why+=(out.why.empty()?"":"+")+std::string(label);
      if(out.why.empty()) {
        gated=true;h=zs-g;int f=0;for(long i:ok)f+=fresh[i];
        src=2*f>=int(ok.size())?Source::kMeasured:Source::kGrid;
      }
    }
    if(!s_.per_keyframe) {
      if(gated)heights_.push_back(h);
      if(!heights_.empty()&&stamp-first_stamp_>=s_.warmup_s) {
        std::vector<double> v=heights_;out.height_m=percentile(v,50);out.source=gated?src:Source::kMedian;
      } else {out.height_m=s_.configured_height_m;out.source=Source::kConfigured;}
      out.has_height=true;return out;
    }
    if(gated&&h>0){has_last_=true;last_h_=h;last_z_=zs;last_c_=c;out.has_height=true;out.height_m=h;out.source=src;return out;}
    if(has_last_&&(c-last_c_).norm()<s_.carry_max_m) {
      out.has_height=true;out.height_m=last_h_+(zs-last_z_);out.source=Source::kCarried;return out;
    }
    out.source=Source::kFallback;return out;
  }

 private:
  struct Entry{double stamp,z;std::uint64_t index;};
  struct Step{double stamp,L;Eigen::Vector2d p;};
  MeasuredSetting s_;
  std::map<std::pair<long,long>,std::vector<Entry>> cells_;
  std::deque<Step> path_;
  std::vector<double> heights_;
  std::uint64_t index_{0};double first_stamp_{-1};
  bool has_last_{false};double last_h_{0},last_z_{0};Eigen::Vector2d last_c_{0,0};
};

}  // namespace skid_keyframe::ground
