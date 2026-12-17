#pragma once
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <deque>
#include <vector>
#include <cmath>
namespace hexplore_aerial {
// Causal robust quadratic regression at the latest acquisition time. Positions
// and timestamps remain unchanged; no velocity/acceleration clipping or zero
// prior is used. The bounded window smooths jitter but can lag changing dynamics.
class DerivativeEstimator {
 public:
  struct Estimate {bool valid=false;Eigen::Vector3d velocity=Eigen::Vector3d::Zero(),acceleration=Eigen::Vector3d::Zero();};
  explicit DerivativeEstimator(double window=2.5,double support=.6,double gap=.25):window_(window),support_(support),gap_(gap){}
  void reset(){samples_.clear();}
  Estimate update(double stamp,const Eigen::Vector3d& position) {
    Estimate out;if(!std::isfinite(stamp)||!position.allFinite())return out;
    if(!samples_.empty()) {
      double dt=stamp-samples_.back().stamp;
      if(dt<=0)return out;
      if(dt>gap_)samples_.clear();
    }
    samples_.push_back({stamp,position});
    while(!samples_.empty()&&stamp-samples_.front().stamp>window_+1e-6)samples_.pop_front();
    if(samples_.size()<5||stamp-samples_.front().stamp<support_-1e-6)return out;
    for(int axis=0;axis<3;++axis) {
      std::vector<double> weights(samples_.size(),1.);Eigen::Vector3d coefficient=Eigen::Vector3d::Zero();
      for(int iteration=0;iteration<3;++iteration) {
        Eigen::Matrix3d normal=Eigen::Matrix3d::Zero();Eigen::Vector3d rhs=Eigen::Vector3d::Zero();
        for(std::size_t i=0;i<samples_.size();++i) {
          const double t=samples_[i].stamp-stamp;const Eigen::Vector3d row(1,t,.5*t*t);
          normal+=weights[i]*row*row.transpose();rhs+=weights[i]*row*(samples_[i].position[axis]-position[axis]);
        }
        Eigen::LDLT<Eigen::Matrix3d> factor(normal);if(factor.info()!=Eigen::Success||factor.vectorD().minCoeff()<1e-10)return out;
        coefficient=factor.solve(rhs);if(!coefficient.allFinite())return out;
        for(std::size_t i=0;i<samples_.size();++i) {
          const double t=samples_[i].stamp-stamp;const Eigen::Vector3d row(1,t,.5*t*t);
          const double residual=std::abs(samples_[i].position[axis]-position[axis]-row.dot(coefficient));
          weights[i]=std::min(1.,.045/std::max(residual,1e-9));
        }
      }
      out.velocity[axis]=coefficient[1];out.acceleration[axis]=coefficient[2];
    }
    out.valid=true;return out;
  }
 private:
  struct Sample {double stamp;Eigen::Vector3d position;};
  double window_,support_,gap_;
  std::deque<Sample> samples_;
};
}
