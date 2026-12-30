// From FUEL (https://github.com/HKUST-Aerial-Robotics/FUEL), commit 662dd23c7b52b258d3c4a0155ff6632118e8984f,
// changed for this package. GPL-3.0: see LICENSE and README.md in vendor/fuel.
#include <plan_env/raycast.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
bool gridRepresentable(const Eigen::Vector3d& p) {
  if (!p.allFinite()) return false;
  for (int axis = 0; axis < 3; ++axis) {
    const double cell = std::floor(p[axis]);
    if (cell < std::numeric_limits<int>::min() || cell > std::numeric_limits<int>::max()) return false;
  }
  return true;
}
bool within(const Eigen::Vector3d& p, const Eigen::Vector3d& min, const Eigen::Vector3d& max) {
  return (p.array() >= min.array()).all() && (p.array() < max.array()).all();
}
}

double signum(double x) { return (x > 0) - (x < 0); }
double mod(double value, double modulus) { return std::fmod(std::fmod(value, modulus) + modulus, modulus); }

double intbound(double s, double ds) {
  if (!std::isfinite(s) || !std::isfinite(ds) || ds == 0) return inf;
  // Use the actual containing cell boundary. Modulo rounds small negative
  // coordinates to zero and would skip a boundary near the own-frame origin.
  const double cell = std::floor(s);
  return ds > 0 ? (cell + 1. - s) / ds : (s - cell) / -ds;
}

bool RayCaster::setInput(const Eigen::Vector3d& start, const Eigen::Vector3d& end) {
  valid_ = false;
  remaining_steps_ = 0;
  if (!gridRepresentable(start) || !gridRepresentable(end)) return false;
  start_ = start; end_ = end;
  x_ = int(std::floor(start.x())); y_ = int(std::floor(start.y())); z_ = int(std::floor(start.z()));
  endX_ = int(std::floor(end.x())); endY_ = int(std::floor(end.y())); endZ_ = int(std::floor(end.z()));
  const Eigen::Vector3d direction = end - start;
  // Real geometric direction is essential: integer endpoint deltas describe
  // a different ray and can incorrectly mark unmeasured voxels free.
  stepX_ = int(signum(direction.x())); stepY_ = int(signum(direction.y())); stepZ_ = int(signum(direction.z()));
  tMaxX_ = x_ == endX_ ? inf : intbound(start.x(), direction.x());
  tMaxY_ = y_ == endY_ ? inf : intbound(start.y(), direction.y());
  tMaxZ_ = z_ == endZ_ ? inf : intbound(start.z(), direction.z());
  tDeltaX_ = direction.x() == 0 ? inf : 1. / std::abs(direction.x());
  tDeltaY_ = direction.y() == 0 ? inf : 1. / std::abs(direction.y());
  tDeltaZ_ = direction.z() == 0 ? inf : 1. / std::abs(direction.z());
  remaining_steps_ = std::uint64_t(std::abs(std::int64_t(endX_) - x_)) +
                     std::uint64_t(std::abs(std::int64_t(endY_) - y_)) +
                     std::uint64_t(std::abs(std::int64_t(endZ_) - z_));
  valid_ = true;
  return remaining_steps_ > 0;
}

bool RayCaster::reachedEnd() const {
  return valid_ && x_ == endX_ && y_ == endY_ && z_ == endZ_;
}

bool RayCaster::step(Eigen::Vector3d& ray_pt) {
  if (!valid_) {
    ray_pt.setConstant(std::numeric_limits<double>::quiet_NaN());
    return false;
  }
  ray_pt = Eigen::Vector3d(x_, y_, z_);
  if (reachedEnd()) return false;
  if (!remaining_steps_) { valid_ = false; return false; }
  // An axis becomes inactive at its endpoint cell. Thus floating-point ties
  // cannot move it past the endpoint and make exact termination impossible.
  if (tMaxX_ < tMaxY_ && tMaxX_ < tMaxZ_) {
    if (!std::isfinite(tMaxX_) || x_ == endX_ || stepX_ == 0) { valid_ = false; return false; }
    x_ += stepX_; tMaxX_ = x_ == endX_ ? inf : tMaxX_ + tDeltaX_;
  } else if (tMaxY_ < tMaxZ_) {
    if (!std::isfinite(tMaxY_) || y_ == endY_ || stepY_ == 0) { valid_ = false; return false; }
    y_ += stepY_; tMaxY_ = y_ == endY_ ? inf : tMaxY_ + tDeltaY_;
  } else {
    if (!std::isfinite(tMaxZ_) || z_ == endZ_ || stepZ_ == 0) { valid_ = false; return false; }
    z_ += stepZ_; tMaxZ_ = z_ == endZ_ ? inf : tMaxZ_ + tDeltaZ_;
  }
  --remaining_steps_;
  return true;
}

void RayCaster::setParams(const double& res, const Eigen::Vector3d& origin) {
  valid_ = false;
  resolution_ = res;
  offset_ = half_ - origin / res;
  if (!std::isfinite(res) || res <= 0 || !offset_.allFinite()) resolution_ = std::numeric_limits<double>::quiet_NaN();
}
bool RayCaster::input(const Eigen::Vector3d& start, const Eigen::Vector3d& end) {
  if (!std::isfinite(resolution_) || resolution_ <= 0) { valid_ = false; return false; }
  return setInput(start / resolution_, end / resolution_);
}
bool RayCaster::nextId(Eigen::Vector3i& idx) {
  Eigen::Vector3d cell;
  const bool more = step(cell);
  if (cell.allFinite() && gridRepresentable(cell + offset_)) idx = (cell + offset_).cast<int>();
  else { valid_ = false; return false; }
  return more;
}
bool RayCaster::nextPos(Eigen::Vector3d& pos) {
  Eigen::Vector3d cell;
  const bool more = step(cell);
  pos = (cell + half_) * resolution_;
  return more;
}

void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
             const Eigen::Vector3d& max, int& output_points_cnt, Eigen::Vector3d* output) {
  if (!output) return;
  RayCaster ray;
  if (!ray.setInput(start, end)) return;
  Eigen::Vector3d cell;
  while (ray.step(cell)) if (within(cell, min, max)) output[output_points_cnt++] = cell;
  // The free functions include the endpoint, unlike step().
  if (ray.reachedEnd() && within(cell, min, max)) output[output_points_cnt++] = cell;
}
void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
             const Eigen::Vector3d& max, std::vector<Eigen::Vector3d>* output) {
  if (!output) return;
  output->clear();
  RayCaster ray;
  if (!ray.setInput(start, end)) return;
  Eigen::Vector3d cell;
  while (ray.step(cell)) if (within(cell, min, max)) output->push_back(cell);
  if (ray.reachedEnd() && within(cell, min, max)) output->push_back(cell);
}
