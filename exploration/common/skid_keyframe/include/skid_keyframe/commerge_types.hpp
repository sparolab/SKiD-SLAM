// The two Eigen types that contract.hpp uses from the Commerge C++ library, unchanged
// (sparolab/Commerge 9a9e354, cpp/include/commerge/commerge.hpp). SKiD pins Commerge's commergepp branch, which is
// Python only, so the adapter does not link Commerge.
#pragma once
#include <Eigen/Core>

namespace commerge {
using Pose = Eigen::Matrix4d;
using Cloud = Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>;  // x y z intensity
}  // namespace commerge
