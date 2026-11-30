"""One GNC-Moon-Simulator lifecycle node for an extra MARE rover (scripts/run.sh, FLEET > 1), run inside that
component's GNC image: the node of `package` in namespace `ns`, with the package's config/params.yaml (and the
rover override params_<GNC_ROVER>.yaml, as GNC's launch file), `port_param` set to `port` (rover link tcp_port,
lidar port; none for no port), and /tf remapped into the namespace (each rover's GNC node broadcasts
odom -> base_link). Configured and activated as GNC's own lc_*.launch.py do.

GNC's params.yaml files key their parameters by the bare node name, which ROS 2 applies to the root namespace
only: in /rover<k> the rover node got none of them and failed to configure. They are rewritten under /** here."""
import os
import yaml
import launch
import launch.events
import launch_ros.events.lifecycle
import lifecycle_msgs.msg
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition


def nodes(context):
    get = lambda n: LaunchConfiguration(n).perform(context)
    pkg, ns, port_param, port = get('package'), get('ns'), get('port_param'), get('port')
    params = []
    cfg = os.path.join(get_package_share_directory(pkg), 'config')
    for f in ('params.yaml', 'params_%s.yaml' % os.environ.get('GNC_ROVER', 'leo_raph')):
        if os.path.isfile(os.path.join(cfg, f)):
            doc = yaml.safe_load(open(os.path.join(cfg, f))) or {}
            out = '/tmp/%s_%s_%s' % (ns, pkg, f)
            yaml.safe_dump({'/**': {'ros__parameters': v['ros__parameters']} for v in doc.values()}, open(out, 'w'))
            params.append(out)
    if port_param != 'none':
        params.append({port_param: int(port)})
    node = LifecycleNode(package=pkg, executable='lc_' + pkg, name='lc_' + pkg, namespace=ns, output='screen',
                         respawn=True, parameters=params, remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    change = lambda t: launch.actions.EmitEvent(event=launch_ros.events.lifecycle.ChangeState(
        lifecycle_node_matcher=launch.events.matches_action(node), transition_id=t))
    return [node, change(lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE),
            launch.actions.RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
                entities=[change(lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE)]))]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('package'), DeclareLaunchArgument('ns'),
                              DeclareLaunchArgument('port_param', default_value='none'),
                              DeclareLaunchArgument('port', default_value='0'),
                              OpaqueFunction(function=nodes)])
