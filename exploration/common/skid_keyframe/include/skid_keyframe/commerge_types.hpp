// SKiD-SLAM++: the two Eigen types contract.hpp used from the source stack's official Commerge C++ library
// (sparolab/Commerge 9a9e354, cpp/include/commerge/commerge.hpp). SKiD pins Commerge's commergepp branch, which is
// Python only, so the adapter no longer links Commerge; only these types are taken from it, unchanged.
#pragma once
#include <Eigen/Core>

namespace commerge {
using Pose = Eigen::Matrix4d;
using Cloud = Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>;  // x y z intensity
}  // namespace commerge
