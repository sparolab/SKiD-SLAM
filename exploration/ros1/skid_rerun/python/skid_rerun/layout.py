"""The Rerun blueprint of the live logger (no ROS): the replay viewer's layout (viewer/rerun/skid_rerun_replay.py).

  columns (default)  Team map | robot1 / robot2 / robot3 maps stacked | chase views, plots row below
  tabs               the left map is Tabs(Team map, robot1 map, robot2 map, robot3 map), chase views right

Entity roots: /server (Team map), /<robot>_map (robot maps), /world (chase views: scene and models), /plots,
/events. A robot map shows by default its own map, trajectory, model, frontiers, planned path and goal, and the
GBPlanner graphs and paths (markers.PLANNER_ON); the analysis layers start hidden and are switched on in the
blueprint panel.
"""
import rerun.blueprint as rrb

from . import markers

ROBOT_LABEL = {'scout': 'Scout', 'husky': 'Husky', 'go1': 'Go1', 'anymal_c': 'ANYmal C', 'drone': 'Drone'}
BACKGROUND = [18, 19, 22]
GRID = rrb.LineGrid3D(visible=True, spacing=10.0, color=[60, 60, 66, 255])
# relative to /<robot>_map: hidden at start
ANALYSIS = ['events', 'analysis', 'frame_axes'] + ['planner/' + v for v in sorted(set(markers.PLANNER_TOPICS.values()))
                                                   if v.split('/')[0] not in markers.PLANNER_ON]


def label(robot, platforms):
    platform = platforms.get(robot, '')
    return '%s (%s)' % (robot, ROBOT_LABEL.get(platform, platform))


def team_name(estimate):
    return ("Team map: %s's estimate of the robot frames, re-placed after each optimisation (each robot in its own "
            "frame until placed) + trajectories" % estimate)


def team_view(name):
    return rrb.Spatial3DView(origin='/server', name=name, background=BACKGROUND, line_grid=GRID,
                             eye_controls=rrb.EyeControls3D(kind=rrb.Eye3DKind.Orbital, position=[-45.0, -55.0, 55.0],
                                                            look_target=[0.0, 0.0, 0.0], eye_up=[0, 0, 1]))


def robot_view(robot):
    root = '/%s_map' % robot
    hidden = {root + '/' + p: rrb.EntityBehavior(visible=False) for p in ANALYSIS}
    return rrb.Spatial3DView(
        origin=root, name='%s map: own map, own frame, GBPlanner graphs' % robot, background=BACKGROUND,
        line_grid=GRID, overrides=hidden,
        eye_controls=rrb.EyeControls3D(kind=rrb.Eye3DKind.FirstPerson, tracking_entity=root + '/chase'))


def chase_view(robot, platforms):
    return rrb.Spatial3DView(
        origin='/world', name='%s: chase view' % label(robot, platforms),
        contents=['+ /world/terrain/**', '+ /world/%s/**' % robot], background=[22, 24, 28],
        line_grid=rrb.LineGrid3D(visible=False),
        eye_controls=rrb.EyeControls3D(kind=rrb.Eye3DKind.FirstPerson,
                                       tracking_entity='/world/%s/local/chase' % robot))


def plots_row():
    # plots from the start to the time cursor
    x_axis = rrb.TimeAxis(view_range=rrb.TimeRange(start=rrb.TimeRangeBoundary.absolute(seconds=0.0),
                                                   end=rrb.TimeRangeBoundary.cursor_relative(seconds=5.0)))
    return rrb.Horizontal(
        rrb.TextDocumentView(origin='/status', name='Run status'),
        rrb.TimeSeriesView(axis_x=x_axis, origin='/plots/rssi', name='RSSI (dBm)'),
        rrb.TimeSeriesView(axis_x=x_axis, origin='/plots/events', name='Events (lane per kind, colour per robot)',
                           axis_y=rrb.ScalarAxis(range=(-0.5, 5.5), zoom_lock=True)),
        rrb.TextLogView(origin='/events', name='Event log'),
        rrb.TimeSeriesView(axis_x=x_axis, origin='/plots/speed', name='Speed (m/s)'),
        rrb.TimeSeriesView(axis_x=x_axis, origin='/plots/distance', name='Distance (m)'),
        rrb.TimeSeriesView(axis_x=x_axis, origin='/plots/rtf', name='Real-time factor'))


def blueprint(robots, platforms, layout='columns', estimate='robot1'):
    chase = rrb.Vertical(*[chase_view(r, platforms) for r in robots])
    if layout == 'tabs':
        top = rrb.Horizontal(rrb.Tabs(team_view('Team map'), *[robot_view(r) for r in robots], active_tab=0), chase,
                             column_shares=[2, 1])
    elif layout == 'columns':
        top = rrb.Horizontal(team_view(team_name(estimate)), rrb.Vertical(*[robot_view(r) for r in robots]), chase,
                             column_shares=[3, 2, 1.5])
    else:
        raise ValueError('layout must be columns or tabs, not %r' % layout)
    return rrb.Blueprint(rrb.Vertical(top, plots_row(), row_shares=[3, 1]),
                         rrb.TimePanel(timeline='sim', state='collapsed'), collapse_panels=True)
