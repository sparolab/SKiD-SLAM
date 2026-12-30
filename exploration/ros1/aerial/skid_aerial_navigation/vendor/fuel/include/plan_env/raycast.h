// From FUEL (https://github.com/HKUST-Aerial-Robotics/FUEL), commit 662dd23c7b52b258d3c4a0155ff6632118e8984f,
// changed for this package. GPL-3.0: see LICENSE and README.md in vendor/fuel.
#ifndef RAYCAST_H_
#define RAYCAST_H_

#include <Eigen/Eigen>
#include <cstdint>
#include <limits>
#include <vector>

double signum(double x);
double mod(double value, double modulus);
double intbound(double s, double ds);
void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
             const Eigen::Vector3d& max, int& output_points_cnt, Eigen::Vector3d* output);
void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
             const Eigen::Vector3d& max, std::vector<Eigen::Vector3d>* output);

class RayCaster {
private:
  Eigen::Vector3d start_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d end_ = Eigen::Vector3d::Zero();
  int x_ = 0, y_ = 0, z_ = 0;
  int endX_ = 0, endY_ = 0, endZ_ = 0;
  int stepX_ = 0, stepY_ = 0, stepZ_ = 0;
  double tMaxX_ = 0, tMaxY_ = 0, tMaxZ_ = 0;
  double tDeltaX_ = 0, tDeltaY_ = 0, tDeltaZ_ = 0;
  std::uint64_t remaining_steps_ = 0;
  bool valid_ = false;
  double resolution_ = std::numeric_limits<double>::quiet_NaN();
  Eigen::Vector3d offset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d half_ = Eigen::Vector3d::Constant(.5);

public:
  void setParams(const double& res, const Eigen::Vector3d& origin);
  bool input(const Eigen::Vector3d& start, const Eigen::Vector3d& end);
  bool nextId(Eigen::Vector3i& idx);
  bool nextPos(Eigen::Vector3d& pos);
  // Grid-coordinate interface. The endpoint voxel is excluded from true
  // steps, but written on the final false step for legacy callers.
  bool setInput(const Eigen::Vector3d& start, const Eigen::Vector3d& end);
  bool step(Eigen::Vector3d& ray_pt);
  // False after invalid input or numeric abort: callers must not treat a
  // prematurely terminated prefix as a complete measured free-space ray.
  bool reachedEnd() const;
};
#endif
