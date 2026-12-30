"""Which waypoint heha_robot_bridge.py passes on with premerge=rssi (HEHA + Ours). No ROS.

Before the robot is in the team HEHA, the rendezvous (its planner under the RSSI guidance) drives it. Once the team
HEHA could drive it, HEHA does, except with guide_until_team_joined (SKID_HEHA_GUIDE_UNTIL_TEAM_JOINED) while the RSSI
inlet of this robot still guides it after its join (/<robot>/rssi_post_join_guidance true: a teammate has not joined
yet and the robot has not reached the hold level, SKID_RSSI_GUIDE_UNTIL_TEAM_JOINED). post_join_guidance is None
until the inlet has said anything (no inlet, or the robot has not joined in the cooperative stage yet): HEHA then
drives, as before.
"""


def rendezvous_drives(team_drives, guide_until_team_joined, post_join_guidance):
    """True: pass the rendezvous waypoint on; False: pass the team HEHA's waypoint on."""
    if not team_drives:
        return True
    return bool(guide_until_team_joined) and post_join_guidance is True
