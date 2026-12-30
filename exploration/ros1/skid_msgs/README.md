# skid_msgs

The messages of the exploration stack, ROS 1 version. The package has no nodes. [`ros2/skid_msgs`](../../ros2/skid_msgs)
has the same messages for ROS 2; change both together.

| Messages | Used for |
|---|---|
| `CommergeDescriptor`, `CommergeScanRequest`, `CommergeScanResponse`, `CommergeRegistrationResult` | keyframes, scans on request, and the result of a registration between two robots |
| `CommergeMapMergeState`, `CommergeMapStatus`, `CommergeMapUpdate`, `CommergeMapDisplaySnapshot` | which robots are joined, their frames, and the maps |
| `PoseReferenceStatus` | the frame and session that a robot's poses belong to |
| `RevisionedCloud`, `RevisionedOdometry`, `RevisionedPoint`, `ObservedVoxels` | sensor data and map evidence in a common frame |
| `ExplorationInfo`, `ValidatedRoadmap`, `Cell`, `Edge`, `CooperativePlan` | exploration state and roadmaps for planners that exchange them |

There are no tests here; the packages that use the messages test them.
