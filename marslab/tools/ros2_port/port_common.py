"""Mechanical ROS 1 -> ROS 2 rewrites shared by all ported packages (types, includes, params)."""
import re, sys, json, os
MSGPKGS = ['std_msgs','geometry_msgs','sensor_msgs','nav_msgs','visualization_msgs','trajectory_msgs','std_srvs','voxblox_msgs','planner_msgs','planner_semantic_msgs','grid_map_msgs','mav_msgs','tf2_msgs','actionlib_msgs']
SRV_PKGS = {'std_srvs'}
MAP = json.load(open(os.path.join(os.path.dirname(__file__), 'msg_map.json')))
TYPES = {}   # 'planner_msgs/pci_geofence' -> ('srv','PciGeofence')
for k, v in MAP['types'].items(): TYPES[k] = v
CONSTS = MAP['consts']
def snake(c):
    # rosidl's camel -> snake (ColorRGBA -> color_rgba, MultiDOFJointTrajectory -> multi_dof_joint_trajectory)
    c = re.sub(r'(.)([A-Z][a-z]+)', r'\1_\2', c)
    return re.sub(r'([a-z0-9])([A-Z])', r'\1_\2', c).lower()
def kind_of(pkg, name):
    t = TYPES.get(f'{pkg}/{name}')
    if t: return t[0], t[1]
    if pkg in SRV_PKGS: return 'srv', name
    return 'msg', name
def rewrite(s):
    # includes  <pkg/Type.h> -> <pkg/kind/type.hpp>
    def inc(m):
        pkg, name = m.group(1), m.group(2)
        kind, camel = kind_of(pkg, name)
        return f'#include <{pkg}/{kind}/{snake(camel)}.hpp>'
    s = re.sub(r'#include\s*[<"](%s)/(\w+)\.h[>"]' % '|'.join(MSGPKGS), inc, s)
    # types pkg::Type[::Request|Response|ConstPtr|Ptr]
    def typ(m):
        pkg, name, rest = m.group(1), m.group(2), m.group(3) or ''
        if name in ('msg', 'srv', 'action'): return m.group(0)
        kind, camel = kind_of(pkg, name)
        if rest in ('::ConstPtr',): rest = '::ConstSharedPtr'
        elif rest in ('::Ptr',): rest = '::SharedPtr'
        return f'{pkg}::{kind}::{camel}{rest}'
    s = re.sub(r'\b(%s)::(\w+)(::ConstPtr|::Ptr|::Request|::Response)?\b' % '|'.join(MSGPKGS), typ, s)
    # message constants kFoo -> K_FOO for our interface packages
    for key, new in CONSTS.items():
        pkg, base, old = key.split('/')
        s = re.sub(r'\b%s\b' % re.escape(old), new, s) if re.search(r'(%s)::(msg|srv)::\w+::%s\b' % (pkg, old), s) else s
    s = s.replace('#include <ros/ros.h>', '#include <rclcpp/rclcpp.hpp>\n#include <ros1_compat/ros1_compat.h>')
    s = s.replace('#include <ros/node_handle.h>', '#include <rclcpp/rclcpp.hpp>\n#include <ros1_compat/ros1_compat.h>')
    s = s.replace('#include <pcl_ros/point_cloud.h>', '#include <pcl_conversions/pcl_conversions.h>')
    s = s.replace('#include <eigen_conversions/eigen_msg.h>', '#include <tf2_eigen/tf2_eigen.hpp>')
    s = s.replace('#include <tf/tf.h>', '#include <ros1_compat/ros1_compat.h>')
    s = s.replace('#include <tf/transform_datatypes.h>', '#include <ros1_compat/ros1_compat.h>')
    s = re.sub(r'#include <tf/transform_listener\.h>', '#include <tf2_ros/buffer.h>\n#include <tf2_ros/transform_listener.h>', s)
    s = re.sub(r'#include <tf/transform_broadcaster\.h>', '#include <tf2_ros/transform_broadcaster.h>', s)
    s = re.sub(r'#include <tf2_ros/buffer\.h>', '#include <tf2_ros/buffer.h>', s)
    return s
def rewrite_params(s, nh_names=('nh_private', 'nh_private_', 'nh', 'nh_', 'pnh', 'pnh_')):
    # nh.param("name", var, default);  ->  var = ros1_compat::param<decay>("name", default);
    pat = re.compile(r'\b(%s)\.param(<[^>]+>)?\(\s*("[^"]*"|[\w.:+ "]+?)\s*,\s*([^,;]+?)\s*,\s*([^;]+?)\)\s*;' % '|'.join(nh_names), re.S)
    def p(m):
        name, var, default = m.group(3), m.group(4), m.group(5)
        return f'{var} = ros1_compat::param<std::decay_t<decltype({var})>>({name}, {default});'
    s = pat.sub(p, s)
    # nh.getParam("name", var)  -> ros1_compat::getParam("name", var)
    s = re.sub(r'\b(%s)\.getParam\(' % '|'.join(nh_names), 'ros1_compat::getParam(', s)
    return s
if __name__ == '__main__':
    for f in sys.argv[1:]:
        t = open(f).read(); n = rewrite_params(rewrite(t))
        if n != t: open(f, 'w').write(n)
