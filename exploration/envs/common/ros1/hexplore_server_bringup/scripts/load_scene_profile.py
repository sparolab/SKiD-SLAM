#!/usr/bin/env python3
"""Export fleet/scene/shared RSSI profiles; scene RF is always distance-only."""
import os
from pathlib import Path
import re
import shlex
import sys

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config"
SCENES = ("campus", "tunnel", "indoor", "large_mine", "military_fortress", "travel_hill", "small_maze", "forest", "urban_street")
FLEETS = ("heterogeneous", "scouts")


def load_profile(scene, environment=None):
    environment = os.environ if environment is None else environment
    fleet = environment.get("HEX_FLEET", "heterogeneous")
    if scene not in SCENES or fleet not in FLEETS:
        raise ValueError("Unknown scene/fleet: %s/%s" % (scene, fleet))
    scene_path = CONFIG / "scenes" / (scene + ".yaml")
    reference = environment.get("HEX_REFERENCE_SCENE", "large_mine" if scene == "small_maze" else scene)
    if reference != scene and reference not in ("large_mine", "campus"):
        raise ValueError("Comparison settings must come from large_mine or campus")
    if reference == "small_maze":
        raise ValueError("small_maze takes its comparison settings from large_mine or campus")
    reference_path = CONFIG / "scenes" / (reference + ".yaml")
    fleet_path = CONFIG / "fleets" / (fleet + ".yaml")
    with fleet_path.open() as stream:
        profile = yaml.safe_load(stream) or {}
    with reference_path.open() as stream:
        profile.update(yaml.safe_load(stream) or {})
    scene_fleet_path = CONFIG / "fleets" / (fleet + "_" + reference + ".yaml")
    if scene_fleet_path.is_file():
        with scene_fleet_path.open() as stream:
            profile.update(yaml.safe_load(stream) or {})
    if reference != scene:
        spawn = re.compile(r"HEX_R[123]_(X|Y|Z|ROLL|PITCH|YAW)$")
        profile = {key: value for key, value in profile.items() if not spawn.fullmatch(key)}
        with scene_path.open() as stream:
            scene_settings = yaml.safe_load(stream) or {}
        profile.update({key: value for key, value in scene_settings.items()
                        if spawn.fullmatch(key) or key in ("HEX_INDEPENDENT_RSSI", "HEX_ROBOT_COUNT")})
    profile["HEX_REFERENCE_SCENE"] = reference
    # RSSI settings are common across scenes; old scene-specific multipath
    # assumptions must not override the shared Campus configuration.
    with (CONFIG / "rssi_common.yaml").open() as stream:
        profile.update(yaml.safe_load(stream) or {})
    independent = str(environment.get("HEX_INDEPENDENT_RSSI", profile.get("HEX_INDEPENDENT_RSSI", False))).lower() == "true"
    count = int(environment.get("HEX_ROBOT_COUNT", profile.get("HEX_ROBOT_COUNT", 3) if independent else 3))
    if count not in ((1, 2, 3) if independent else (3,)):
        raise ValueError("A reduced robot roster requires independent exploration")
    profile["HEX_ROBOT_COUNT"] = count
    if independent:
        for flag in ("HEX_MTARE_COOPERATIVE", "HEX_MTARE_PREPARE", "HEX_MTARE_BRIDGE_SENSORS", "HEX_COMPARE_LOCAL_GRAPH"):
            if environment.get(flag, "false").lower() == "true":
                raise ValueError(flag + " conflicts with independent exploration")
        with (CONFIG / "rssi_independent.yaml").open() as stream:
            profile.update(yaml.safe_load(stream))
    layout = environment.get("HEX_START_LAYOUT", "default")
    if layout == "far" and scene == "large_mine" and independent:
        with (CONFIG / "scenes" / "large_mine_far.yaml").open() as stream:
            profile.update(yaml.safe_load(stream))
    elif layout != "default":
        raise ValueError("The far start layout is available for independent large_mine runs")
    profile["HEX_FLEET"] = fleet
    odometry_backend = environment.get("HEX_LIO_BACKEND", profile.get("HEX_LIO_BACKEND"))
    if odometry_backend != "gt":
        raise ValueError("HEX_LIO_BACKEND=%s conflicts with the GT odometry requirement; set it to gt." % odometry_backend)
    # Only the spinning OS1 has a drop-in GPU plugin. Livox keeps its CSV rays.
    profile.setdefault("HEX_OS1_GPU", True)
    profile.setdefault("HEX_SUBMAP_CROP_XY_M", 0.0)
    rf_model = environment.get("HEX_RF_MODEL", profile["HEX_RF_MODEL"])
    if rf_model != "distance_only":
        raise ValueError("HEX_RF_MODEL=%s conflicts with distance-only scene RF. "
                         "Unset HEX_RF_MODEL or set distance_only." % rf_model)
    for index in (1, 2, 3):
        for suffix, allowed in (("PLATFORM", ("scout", "husky", "go1", "anymal_c", "drone")),
                                ("LIDAR", ("os1", "avia", "mid360"))):
            key = "HEX_R%d_%s" % (index, suffix)
            value = environment.get(key, profile[key])
            if value not in allowed:
                raise ValueError("%s=%s; expected one of %s" % (key, value, allowed))
        if (environment.get("HEX_DRONE_MODE", "planar") == "aerial" and
                environment.get("HEX_R%d_PLATFORM" % index, profile["HEX_R%d_PLATFORM" % index]) == "drone" and
                environment.get("HEX_R%d_LIDAR" % index, profile["HEX_R%d_LIDAR" % index]) != "mid360"):
            raise ValueError("Aerial drone requires exactly one MID360: set HEX_R%d_LIDAR=mid360" % index)
    platforms = [environment.get("HEX_R%d_PLATFORM" % i, profile["HEX_R%d_PLATFORM" % i])
                 for i in (1, 2, 3)]
    # Exploration planner of each ground robot: tare, or GBPlanner 3 without / with CUTE.
    # A robot with gbplanner/cute explores on its own, so the TARE-only team modes cannot include it.
    planners = ("tare", "gbplanner", "cute")
    fleet_planner = environment.get("HEX_PLANNER", "tare")
    if fleet_planner not in planners:
        raise ValueError("HEX_PLANNER=%s; expected one of %s" % (fleet_planner, planners))
    heha_robots = (environment.get("HEX_HEHA_ROBOTS", "robot1,robot2").split(",")
                   if environment.get("HEX_TEAM_PLANNER", "mtare") == "heha" else [])
    for index, platform in enumerate(platforms, 1):
        key = "HEX_R%d_PLANNER" % index
        planner = environment.get(key, fleet_planner)
        if planner not in planners:
            raise ValueError("%s=%s; expected one of %s" % (key, planner, planners))
        if planner != "tare" and platform == "drone":
            # HEX_PLANNER means every ground robot: the drone stays on TARE. Its own HEX_R<n>_PLANNER=gbplanner
            # selects GBPlanner 3 in its aerial mode, which needs the flying drone (HEX_DRONE_MODE=aerial).
            if key not in environment:
                planner = "tare"
            elif planner != "gbplanner" or environment.get("HEX_DRONE_MODE", "planar") != "aerial":
                raise ValueError("%s=%s: robot%d is a drone. A drone runs tare, or gbplanner (GBPlanner 3 in its "
                                 "aerial mode) together with HEX_DRONE_MODE=aerial" % (key, planner, index))
        if planner != "tare" and index <= count:
            if platform not in ("scout", "husky", "anymal_c", "drone"):
                raise ValueError("%s=%s has no configuration for platform %s "
                                 "(hexplore_hardware/config/gbplanner)" % (key, planner, platform))
            # With HEX_HEHA_PREMERGE=rssi in the fleet the planner drives the robot only before the merge (its
            # waypoint reaches heha_robot_bridge as gradient_nominal_waypoint, as TARE's does); otherwise HEHA
            # replaces the planner from the start.
            heha_after_merge_only = (environment.get("HEX_HEHA_PREMERGE", "heha") == "rssi" and not independent)
            if "robot%d" % index in heha_robots and not heha_after_merge_only:
                raise ValueError("robot%d is planned by HEHA (HEX_HEHA_ROBOTS) and cannot also run %s" % (index, planner))
            # With HEX_MUITARE_PREMERGE=ours the planner drives the robot only before the merge; TARE runs beside it
            # for M-TARE's handoff (include/robot.launch, premerge_shadow_tare).
            shadow_tare = environment.get("HEX_MUITARE_PREMERGE", "") == "ours" and not independent
            for flag in ("HEX_MTARE_COOPERATIVE", "HEX_MTARE_PREPARE", "HEX_MTARE_BRIDGE_SENSORS", "HEX_COMPARE_LOCAL_GRAPH"):
                if shadow_tare and flag == "HEX_MTARE_COOPERATIVE":
                    continue
                if environment.get(flag, "false").lower() == "true":
                    raise ValueError("%s needs TARE on every ground robot; robot%d runs %s" % (flag, index, planner))
        profile[key] = planner
    profile["HEX_PLANNER"] = fleet_planner
    # Navigation layer of each ground robot: the AEDE local planner (default) or ART Planner (art). Separate
    # from the exploration planner. Nothing is exported for "default": that condition stays as it was.
    navs = ("default", "art")
    fleet_nav = environment.get("HEX_NAV", "default")
    if fleet_nav not in navs:
        raise ValueError("HEX_NAV=%s; expected one of %s" % (fleet_nav, navs))
    for index, platform in enumerate(platforms, 1):
        key = "HEX_R%d_NAV" % index
        nav = environment.get(key, fleet_nav)
        if nav not in navs:
            raise ValueError("%s=%s; expected one of %s" % (key, nav, navs))
        if nav == "art" and platform == "drone":
            if key in environment:
                raise ValueError("%s=art: robot%d is a drone. ART Planner plans for ground robots on a height map; "
                                 "the drone keeps its own navigation (unset %s)" % (key, index, key))
            nav = "default"   # HEX_NAV=art means every ground robot
        if nav == "art" and index <= count:
            if platform not in ("anymal_c", "scout", "husky"):
                raise ValueError("%s=art has no configuration for platform %s "
                                 "(hexplore_hardware/config/art)" % (key, platform))
            if platform != "anymal_c":
                print("load_scene_profile: robot%d (%s) navigates with ART Planner, a planner for legged robots; "
                      "its wheels are treated as four feet (hexplore_hardware/config/art/%s)"
                      % (index, platform, platform), file=sys.stderr)
        if nav != "default":
            profile[key] = nav
    affinity = "solid" if all(p == "scout" for p in platforms) else "inlier"
    requested = environment.get("HEX_AFFINITY", affinity)
    if requested != affinity:
        raise ValueError("HEX_AFFINITY=%s conflicts with platforms %s; required %s. "
                         "Unset HEX_AFFINITY to select it from the fleet." % (requested, platforms, affinity))
    profile["HEX_AFFINITY"] = affinity
    return profile, scene_path, fleet_path


def main():
    profile, scene_path, fleet_path = load_profile(sys.argv[1] if len(sys.argv) > 1 else "campus")
    for key, value in profile.items():
        if key not in os.environ:
            value = ("true" if value else "false") if isinstance(value, bool) else str(value)
            print("export %s=%s" % (key, shlex.quote(value)))
    print("export HEX_SCENE_PROFILE=%s" % shlex.quote(str(scene_path)))
    print("export HEX_FLEET_PROFILE=%s" % shlex.quote(str(fleet_path)))


if __name__ == "__main__":
    main()
