"""One fixed colour per robot, used everywhere (RViz and Rerun), and the colour of a merged group."""

# robot1 (Scout) orange, robot2 (ANYmal C) green, robot3 (drone) blue, robot4 (second Scout) yellow; RGB 0-255.
ROBOT_COLORS = {
    'robot1': (242, 140, 40),
    'robot2': (46, 194, 126),
    'robot3': (61, 142, 240),
    'robot4': (240, 214, 62),
}
FALLBACK = (200, 200, 200)
# maps of robots drawn at their aligned pose: one shared light colour
GROUP_COLOR = (205, 105, 255)  # violet: maps of a merged group (not white, no robot's own hue)
PLANNED_PATH = (170, 90, 230)
TRAIL = (140, 210, 255)
TRAVERSABLE = (60, 190, 90)
RISKY = (245, 150, 40)
BLOCKED = (200, 50, 50)
OCCUPIED = (150, 155, 165)


def robot_color(robot):
    return ROBOT_COLORS.get(robot, FALLBACK)


def map_colors(robots, aligned):
    """Colour of each robot's map: the group colour for the robots drawn at their aligned pose once at least two
    are, else the robot's own. `aligned` is a predicate robot -> bool."""
    joined = [r for r in robots if aligned(r)]
    grouped = set(joined) if len(joined) >= 2 else set()
    return {r: (GROUP_COLOR if r in grouped else robot_color(r)) for r in robots}


def rviz(color):
    """'r; g; b' as RViz writes colours."""
    return '%d; %d; %d' % tuple(color)
