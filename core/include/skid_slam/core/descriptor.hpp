// Place-recognition descriptor of a keyframe: SOLiD or InLiER tokens + keypoints.
//
// KeyframeDescriptor derives from solid::Descriptor so that code written for the SOLiD-only keyframe
// (kf.descriptor.rsolid / .asolid) keeps compiling and behaving as before; `type` says which payload is valid.
#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <solid/descriptor.hpp>

namespace skid_slam {

enum class DescriptorType
{
    SOLiD,   // sparolab/SOLiD range + angle signatures (rsolid, asolid)
    InLiER,  // LTU-RAI/InLiER tokens + keypoints (the format the exploration framework's adapters send and dump)
};

// "solid" | "inlier"
DescriptorType parseDescriptorType(const std::string& name);
std::string toString(DescriptorType type);

// InLiER output of one keyframe, as in the exploration framework's keyframe dump (.kfdump): tokens, their keypoints in the sensor
// frame, and InLiER's sensor -> ground-aligned transform. Plain Eigen/std types: no InLiER header needed here.
struct InlierDescriptor
{
    std::vector<std::uint64_t> tokens;
    Eigen::Matrix<double, Eigen::Dynamic, 3> keypoints;  // one row per token
    Eigen::Matrix4d T_ground = Eigen::Matrix4d::Identity();

    bool empty() const { return tokens.empty(); }
};

struct KeyframeDescriptor : solid::Descriptor
{
    DescriptorType type = DescriptorType::SOLiD;
    InlierDescriptor inlier;  // valid when type == InLiER

    KeyframeDescriptor() = default;
    KeyframeDescriptor(const solid::Descriptor& d) : solid::Descriptor(d) {}  // NOLINT: implicit on purpose
    KeyframeDescriptor& operator=(const solid::Descriptor& d)
    {
        solid::Descriptor::operator=(d);
        type = DescriptorType::SOLiD;
        inlier = InlierDescriptor();
        return *this;
    }
};

// InLiER encoding as in the exploration framework's keyframe adapter: the sensor-frame scan voxelised at voxel_size (one point per
// voxel), InLiER's own RANSAC ground plane, default InLiERConfig (the matcher uses the same grid).
// Throws std::runtime_error when the library was built without SKID_WITH_INLIER.
InlierDescriptor encodeInlier(const std::vector<Eigen::Vector3f>& points, double voxel_size = 0.5);

}  // namespace skid_slam
