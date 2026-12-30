// Reader of keyframe dumps (<run>/keyframes/<robot>.kfdump), written by the exploration's keyframe adapter
// (skid_keyframe official_keyframe_adapter, Adapter::dump). One record, little endian, no padding:
//   u32 magic "KFD1" (0x3144464B) | u64 keyframe id | f64 source stamp (s) | u64 origin epoch
//   | 16 f64 sensor pose in the robot's local map (row-major) | 16 f64 InLiER T_ground (row-major)
//   | u32 K | K u64 tokens | K x 3 f64 keypoints (sensor frame)
//   | u32 N | N x 3 f32 voxelised points InLiER encoded (sensor frame)
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "skid_slam/core/descriptor.hpp"

namespace skid_slam {
namespace replay {

struct KfdumpRecord
{
    std::uint64_t id = 0;
    double stamp = 0;
    std::uint64_t epoch = 0;
    Eigen::Matrix4d T_local_sensor = Eigen::Matrix4d::Identity();
    InlierDescriptor inlier;                // tokens, keypoints, T_ground
    std::vector<Eigen::Vector3f> points;    // voxelised scan, sensor frame
};

struct KfdumpFile
{
    std::vector<KfdumpRecord> records;
    bool truncated = false;  // the last record was cut (a run stopped during a write); it is not in `records`
};

// Throws std::runtime_error when the file cannot be opened or a record has a wrong magic number.
KfdumpFile readKfdump(const std::string& path);

// Writes records in the same format (tests, re-encoded dumps).
void writeKfdump(const std::string& path, const std::vector<KfdumpRecord>& records);

}  // namespace replay
}  // namespace skid_slam
