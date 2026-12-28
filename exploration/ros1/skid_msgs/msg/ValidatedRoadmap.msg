# Directed graph checked by the publishing robot in the enclosing
# ExplorationInfo's common frame and planning session. Node zero is its
# current body position. Each edge is exactly the segment between its nodes.
uint64 generation
geometry_msgs/Point[] nodes
uint32[] edge_from
uint32[] edge_to
