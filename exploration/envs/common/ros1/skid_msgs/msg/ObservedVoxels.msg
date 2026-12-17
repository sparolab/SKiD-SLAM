# Measured occupancy evidence; this is not a LiDAR scan or a driveability map.
# intensity 0 means observed ray, 100 means measured hit; missing is unknown.
std_msgs/Header header
string map_transform_revision
uint64 generation
float64 resolution
geometry_msgs/Point grid_origin
sensor_msgs/PointCloud2 voxels
