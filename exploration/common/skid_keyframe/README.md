# skid_keyframe (no ROS)

Headers of the keyframe node, one copy for ROS 1 and ROS 2:

- `inlierpp_uplink.hpp`: packs a keyframe with InLiER tokens for sending
- `inlier_ground.hpp`, `inlier_measured_ground.hpp`: the height of the ground that InLiER needs
- `commerge_types.hpp`: two types from [Commerge](https://github.com/sparolab/Commerge)

Users: [`ros1/skid_keyframe`](../../ros1/skid_keyframe) and [`ros2/skid_keyframe`](../../ros2/skid_keyframe).

Test: `test/test_inlier_ground.cpp`, built and run by those two packages.
