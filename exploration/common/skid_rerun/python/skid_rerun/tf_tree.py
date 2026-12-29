"""A small transform tree of one robot's frames (no ROS): latest transform per edge, lookup by search."""
from collections import deque

from .frames import IDENTITY, compose, inverse


class TfTree:
    def __init__(self, blocked=()):
        self.edges = {}  # (parent, child) -> parent_from_child
        self.neighbours = {}
        self.blocked = set(blocked)  # frames a lookup never passes through (e.g. the odometry frame)

    def set(self, parent, child, pose):
        if (parent, child) not in self.edges:
            self.neighbours.setdefault(parent, set()).add(child)
            self.neighbours.setdefault(child, set()).add(parent)
        self.edges[(parent, child)] = pose

    def lookup(self, target, source):
        """target_from_source, or None when the two frames are not connected."""
        if target == source:
            return IDENTITY
        previous = {target: None}
        queue = deque([target])
        while queue:
            frame = queue.popleft()
            if frame == source:
                break
            for n in self.neighbours.get(frame, ()):
                if n not in previous and (n == source or n not in self.blocked):
                    previous[n] = frame
                    queue.append(n)
        if source not in previous:
            return None
        pose, frame = IDENTITY, source
        while frame != target:
            parent = previous[frame]
            edge = self.edges.get((parent, frame))
            step = edge if edge is not None else inverse(self.edges[(frame, parent)])
            pose = compose(step, pose)
            frame = parent
        return pose
