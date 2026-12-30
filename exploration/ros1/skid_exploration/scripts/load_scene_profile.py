#!/usr/bin/env python3
"""Export fleet/scene/shared RSSI profiles; scene RF is always distance-only."""
import os
from pathlib import Path
import re
import shlex
import sys

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config"
SCENES = ("campus", "tunnel", "indoor", "mine", "military_fortress", "travel_hill", "small_maze", "forest", "urban_street")
FLEETS = ("heterogeneous", "scouts", "heterogeneous_four")
HARDWARE = Path(__file__).resolve().parents[2] / "skid_hardware" / "config"


def roster(profile):
    """The robot numbers of a fleet file, 1..N: one SKID_R<n>_PLATFORM per robot."""
    numbers = sorted(int(m.group(1)) for m in (re.fullmatch(r"SKID_R(\d+)_PLATFORM", key) for key in profile) if m)
    # the merge's robot-frame graph names a robot by the last digit of its name: at most robot9
    if not numbers or numbers != list(range(1, len(numbers) + 1)) or len(numbers) > 9:
        raise ValueError("A fleet file needs SKID_R1_PLATFORM .. SKID_R<N>_PLATFORM without a gap (N <= 9), not %s"
                         % numbers)
    return numbers


def check_complete(value_of, index, platform, planner):
    """A robot beyond the three the launch files have defaults for: every setting must be given and every
    configuration of its platform must exist. Nothing is taken over from another platform."""
    missing = ["SKID_R%d_%s" % (index, suffix) for suffix in ("X", "Y", "Z", "YAW", "LIDAR", "LIO_BACKEND", "PLANNER")
               if value_of("SKID_R%d_%s" % (index, suffix)) in (None, "")]
    if value_of("SKID_R%d_LIDAR" % index) == "os1":
        missing += ["SKID_R%d_%s" % (index, suffix) for suffix in ("LASERS", "VFOV")
                    if value_of("SKID_R%d_%s" % (index, suffix)) in (None, "")]
    if missing:
        raise ValueError("robot%d (%s): not set: %s (fleet file config/fleets/<fleet>.yaml, start pose in "
                         "config/fleets/<fleet>_<scene>.yaml)" % (index, platform, ", ".join(missing)))
    variant = "gbplanner3" if planner == "gbplanner" else planner
    needed = [HARDWARE / "navigation" / (platform + ".yaml"), HARDWARE / "coop" / (platform + ".yaml"),
              HARDWARE / "gbplanner" / platform / variant / "gbplanner_config.yaml"]
    for path in needed:
        if not path.is_file():
            raise ValueError("robot%d (%s): no configuration %s" % (index, platform, path))


def load_profile(scene, environment=None):
    environment = os.environ if environment is None else environment
    fleet = environment.get("SKID_FLEET", "heterogeneous")
    if scene not in SCENES or fleet not in FLEETS:
        raise ValueError("Unknown scene/fleet: %s/%s" % (scene, fleet))
    scene_path = CONFIG / "scenes" / (scene + ".yaml")
    reference = environment.get("SKID_REFERENCE_SCENE", "mine" if scene == "small_maze" else scene)
    if reference != scene and reference not in ("mine", "campus"):
        raise ValueError("Comparison settings must come from mine or campus")
    if reference == "small_maze":
        raise ValueError("small_maze takes its comparison settings from mine or campus")
    reference_path = CONFIG / "scenes" / (reference + ".yaml")
    fleet_path = CONFIG / "fleets" / (fleet + ".yaml")
    with fleet_path.open() as stream:
        profile = yaml.safe_load(stream) or {}
    robots = roster(profile)
    stray = sorted(key for key in environment if re.match(r"SKID_R[1-9]_", key) and int(key[6]) > len(robots))
    if stray:
        raise ValueError("%s: fleet %s has %d robots" % (", ".join(stray), fleet, len(robots)))
    with reference_path.open() as stream:
        profile.update(yaml.safe_load(stream) or {})
    scene_fleet_path = CONFIG / "fleets" / (fleet + "_" + reference + ".yaml")
    if scene_fleet_path.is_file():
        with scene_fleet_path.open() as stream:
            profile.update(yaml.safe_load(stream) or {})
    if reference != scene:
        # what belongs to the place and not to the comparison: start poses and planning box
        place = re.compile(r"SKID_(R[1-9]_(X|Y|Z|ROLL|PITCH|YAW)|GB_(BOUND_XY|BOUND_Z|AERIAL_Z_MIN|AERIAL_Z_MAX))$")
        profile = {key: value for key, value in profile.items() if not place.fullmatch(key)}
        with scene_path.open() as stream:
            scene_settings = yaml.safe_load(stream) or {}
        profile.update({key: value for key, value in scene_settings.items()
                        if place.fullmatch(key) or key in ("SKID_INDEPENDENT_RSSI", "SKID_ROBOT_COUNT")})
    profile["SKID_REFERENCE_SCENE"] = reference
    # The RSSI settings are the same for every scene: they are read last and override what a scene file says.
    with (CONFIG / "rssi_common.yaml").open() as stream:
        profile.update(yaml.safe_load(stream) or {})
    independent = str(environment.get("SKID_INDEPENDENT_RSSI", profile.get("SKID_INDEPENDENT_RSSI", False))).lower() == "true"
    count = int(environment.get("SKID_ROBOT_COUNT", profile.get("SKID_ROBOT_COUNT", 3) if independent else len(robots)))
    if count not in (robots if independent else (len(robots),)):
        raise ValueError("A reduced robot roster requires independent exploration (fleet %s: %d robots, asked %d)"
                         % (fleet, len(robots), count))
    profile["SKID_ROBOT_COUNT"] = count
    if independent:
        for flag in ("SKID_MTARE_COOPERATIVE", "SKID_MTARE_PREPARE", "SKID_MTARE_BRIDGE_SENSORS"):
            if environment.get(flag, "false").lower() == "true":
                raise ValueError(flag + " conflicts with independent exploration")
    if environment.get("SKID_START_LAYOUT", "default") != "default":
        raise ValueError("SKID_START_LAYOUT: only default; start poses are set in the run profile (SKID_R<n>_X, _Y, _Z, _YAW)")
    profile["SKID_FLEET"] = fleet
    # Odometry backend: gt (default, Gazebo-GT-derived), fastlio, kissicp or kissimu; per robot SKID_R<N>_LIO_BACKEND.
    backends = ("gt", "fastlio", "kissicp", "kissimu")
    odometry_backend = environment.get("SKID_LIO_BACKEND", profile.get("SKID_LIO_BACKEND", "gt"))
    # fastlio_hf (FAST-LIO + Holistic Fusion) is not supported; a profile that names it is refused with its own message.
    for key in ["SKID_LIO_BACKEND"] + ["SKID_R%d_LIO_BACKEND" % n for n in robots]:
        if environment.get(key, profile.get(key)) == "fastlio_hf":
            raise ValueError("%s=fastlio_hf: removed (Holistic Fusion); use fastlio" % key)
    if odometry_backend not in backends:
        raise ValueError("SKID_LIO_BACKEND=%s; expected one of %s" % (odometry_backend, backends))
    profile["SKID_LIO_BACKEND"] = odometry_backend
    for index in robots:
        key = "SKID_R%d_LIO_BACKEND" % index
        value = environment.get(key, profile.get(key, odometry_backend))
        # bievr (BIEVR-LIO, LiDAR + IMU; optional, needs its own build) is the ANYmal C's only, never fleet-wide
        anymal = environment.get("SKID_R%d_PLATFORM" % index, profile["SKID_R%d_PLATFORM" % index]) == "anymal_c"
        if value not in backends and not (anymal and value == "bievr"):
            raise ValueError("%s=%s; expected one of %s%s" % (key, value, backends, " or bievr" if anymal else ""))
    # Only the spinning OS1 has a drop-in GPU plugin. Livox keeps its CSV rays.
    profile.setdefault("SKID_OS1_GPU", True)
    rf_model = environment.get("SKID_RF_MODEL", profile["SKID_RF_MODEL"])
    if rf_model != "distance_only":
        raise ValueError("SKID_RF_MODEL=%s conflicts with distance-only scene RF. "
                         "Unset SKID_RF_MODEL or set distance_only." % rf_model)
    for index in robots:
        for suffix, allowed in (("PLATFORM", ("scout", "husky", "go1", "anymal_c", "drone")),
                                ("LIDAR", ("os1", "avia", "mid360"))):
            key = "SKID_R%d_%s" % (index, suffix)
            value = environment.get(key, profile[key])
            if value not in allowed:
                raise ValueError("%s=%s; expected one of %s" % (key, value, allowed))
        if (environment.get("SKID_DRONE_MODE", "planar") == "aerial" and
                environment.get("SKID_R%d_PLATFORM" % index, profile["SKID_R%d_PLATFORM" % index]) == "drone" and
                environment.get("SKID_R%d_LIDAR" % index, profile["SKID_R%d_LIDAR" % index]) != "mid360"):
            raise ValueError("Aerial drone requires exactly one MID360: set SKID_R%d_LIDAR=mid360" % index)
    platforms = [environment.get("SKID_R%d_PLATFORM" % i, profile["SKID_R%d_PLATFORM" % i])
                 for i in robots]
    # Exploration planner of each ground robot: tare, or GBPlanner 3 without / with CUTE.
    # A robot with gbplanner/cute explores on its own, so the TARE-only team modes cannot include it.
    # Baseline planners (exploration/baselines/, each with a package of its own): a fixed list, ground robots only.
    # Not named, nothing changes; any other name is refused as before.
    baselines = ("mgg", "heha")
    planners = ("tare", "gbplanner", "cute") + baselines
    fleet_planner = environment.get("SKID_PLANNER", "tare")
    if fleet_planner not in planners:
        raise ValueError("SKID_PLANNER=%s; expected one of %s" % (fleet_planner, planners))
    heha_robots = (environment.get("SKID_HEHA_ROBOTS", "robot1,robot2").split(",")
                   if environment.get("SKID_TEAM_PLANNER", "mtare") == "heha" else [])
    for index, platform in enumerate(platforms, 1):
        key = "SKID_R%d_PLANNER" % index
        planner = environment.get(key, profile.get(key, fleet_planner))
        if planner not in planners:
            raise ValueError("%s=%s; expected one of %s" % (key, planner, planners))
        if planner != "tare" and platform == "drone":
            # SKID_PLANNER means every ground robot: the drone stays on TARE. Its own SKID_R<n>_PLANNER=gbplanner
            # selects GBPlanner 3 in its aerial mode, which needs the flying drone (SKID_DRONE_MODE=aerial).
            if key not in environment and key not in profile:
                planner = "tare"
            elif planner != "gbplanner" or environment.get("SKID_DRONE_MODE", "planar") != "aerial":
                raise ValueError("%s=%s: robot%d is a drone. A drone runs gbplanner (GBPlanner 3 in its "
                                 "aerial mode) together with SKID_DRONE_MODE=aerial" % (key, planner, index))
        if planner != "tare" and index <= count:
            if platform not in ("scout", "husky", "anymal_c", "drone"):
                raise ValueError("%s=%s has no configuration for platform %s "
                                 "(skid_hardware/config/gbplanner)" % (key, planner, platform))
            if planner in baselines and platform not in ("scout", "anymal_c"):
                raise ValueError("%s=%s (baseline) has a configuration for scout and anymal_c only, not %s"
                                 % (key, planner, platform))
            # With SKID_HEHA_PREMERGE=rssi in the fleet the planner drives the robot only before the merge (its
            # waypoint reaches heha_robot_bridge as gradient_nominal_waypoint, as TARE's does); otherwise HEHA
            # replaces the planner from the start.
            heha_after_merge_only = (environment.get("SKID_HEHA_PREMERGE", "heha") == "rssi" and not independent)
            if "robot%d" % index in heha_robots and not heha_after_merge_only:
                raise ValueError("robot%d is planned by HEHA (SKID_HEHA_ROBOTS) and cannot also run %s" % (index, planner))
            # SKID_PREMERGE_EXPLORE=ours means that the planner drives the robot only before the merge and TARE runs
            # beside it for M-TARE's handoff, so SKID_MTARE_COOPERATIVE is allowed with it.
            shadow_tare = environment.get("SKID_PREMERGE_EXPLORE", "") == "ours" and not independent
            for flag in ("SKID_MTARE_COOPERATIVE", "SKID_MTARE_PREPARE", "SKID_MTARE_BRIDGE_SENSORS"):
                if shadow_tare and flag == "SKID_MTARE_COOPERATIVE":
                    continue
                if environment.get(flag, "false").lower() == "true":
                    raise ValueError("%s needs TARE on every ground robot; robot%d runs %s" % (flag, index, planner))
        # No TARE in this tree (include/robot.launch starts GBPlanner 3 / CUTE only): a launched robot left on
        # "tare", which is also what an unset variable means, would have no exploration planner at all.
        solo = environment.get("SKID_SOLO", "")
        # The baseline TARE (exploration/baselines/skid_tare) is named by the robot's own variable, ground robots
        # with a TARE platform file only; it is the one way a launched robot stays on "tare".
        baseline_tare = (planner == "tare" and platform in ("scout", "anymal_c")
                         and "tare" in (environment.get(key), profile.get(key)))
        if planner == "tare" and index <= count and solo in ("", "robot%d" % index) and not baseline_tare:
            if platform == "drone":
                raise ValueError("robot%d (drone) has no exploration planner: set %s=gbplanner together with "
                                 "SKID_DRONE_MODE=aerial (SKID_PLANNER does not apply to a drone; this tree has no "
                                 "TARE planner)" % (index, key))
            raise ValueError("robot%d (%s) has no exploration planner: set %s or SKID_PLANNER to gbplanner or cute "
                             "(unset means tare, and TARE runs only as the baseline %s=tare of a scout or anymal_c)" % (index, platform, key, key))
        if index > 3:
            check_complete(lambda name: environment.get(name, planner if name == key else profile.get(name)),
                           index, platform, planner)
        profile[key] = planner
    profile["SKID_PLANNER"] = fleet_planner
    # Navigation layer of each ground robot: the AEDE local planner (default) or ART Planner (art). Separate
    # from the exploration planner. Nothing is exported for "default".
    navs = ("default", "art")
    fleet_nav = environment.get("SKID_NAV", "default")
    if fleet_nav not in navs:
        raise ValueError("SKID_NAV=%s; expected one of %s" % (fleet_nav, navs))
    for index, platform in enumerate(platforms, 1):
        key = "SKID_R%d_NAV" % index
        nav = environment.get(key, profile.get(key, fleet_nav))
        if nav not in navs:
            raise ValueError("%s=%s; expected one of %s" % (key, nav, navs))
        if nav == "art" and platform == "drone":
            if key in environment:
                raise ValueError("%s=art: robot%d is a drone. ART Planner plans for ground robots on a height map; "
                                 "the drone keeps its own navigation (unset %s)" % (key, index, key))
            nav = "default"   # SKID_NAV=art means every ground robot
        if nav == "art" and index <= count:
            if platform not in ("anymal_c", "scout", "husky"):
                raise ValueError("%s=art has no configuration for platform %s "
                                 "(skid_hardware/config/art)" % (key, platform))
            if platform != "anymal_c":
                print("load_scene_profile: robot%d (%s) navigates with ART Planner, a planner for legged robots; "
                      "its wheels are treated as four feet (skid_hardware/config/art/%s)"
                      % (index, platform, platform), file=sys.stderr)
        if nav != "default":
            profile[key] = nav
    affinity = "solid" if all(p == "scout" for p in platforms) else "inlier"
    requested = environment.get("SKID_AFFINITY", affinity)
    if requested != affinity:
        raise ValueError("SKID_AFFINITY=%s conflicts with platforms %s; required %s. "
                         "Unset SKID_AFFINITY to select it from the fleet." % (requested, platforms, affinity))
    profile["SKID_AFFINITY"] = affinity
    return profile


def main():
    try:
        profile = load_profile(sys.argv[1] if len(sys.argv) > 1 else "campus")
    except ValueError as error:   # a setting that cannot run: one line, not a traceback
        sys.exit("load_scene_profile: %s" % error)
    for key, value in profile.items():
        if key not in os.environ:
            value = ("true" if value else "false") if isinstance(value, bool) else str(value)
            print("export %s=%s" % (key, shlex.quote(value)))


if __name__ == "__main__":
    main()
