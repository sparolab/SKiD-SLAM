"""Per-scene settings (config/scenes/<scene>/) for the launch files.

Every component keeps its full settings in its own config folder (config/gbplanner_ros2/, config/skid/, ...).
A scene folder holds only the keys that differ in that scene, in the same layout; merged() deep-merges them over
the base file and returns the path of the merged file (or the base file when the scene changes nothing).

  config/scenes/<scene>/
    marslab.yaml, fleet_<n>.yaml   MarsLab scene, rover layout (scripts/make_marslab_configs.py)
    fast_lio.yaml, solid.yaml      odometry (config/fastlio/)
    gbplanner.yaml, pci.yaml       GBPlanner (config/gbplanner_ros2/)
    cute.yaml, height_mapping.yaml CUTE-Planner (config/cute_ros2/)
    heuristic_travel.yaml          CUTE heuristic traversability thresholds (config/cute_ros2/)
    gsat_travel.yaml               GSAT travel map (config/gsat/); model runs/gsat/marslab_<scene>.pth
    skid.yaml                      SKiD-SLAM (config/skid/marslab.yaml)
    routes.yaml                    fixed routes (GSAT collection, tools/skid)
"""
import os
import tempfile

import yaml

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
SCENES = os.path.join(ROOT, 'config', 'scenes')
DEFAULT = os.environ.get('SCENE', 'main_crater')


def scene_dir(scene):
    path = os.path.join(SCENES, scene)
    if not os.path.isdir(path):
        raise RuntimeError(f"unknown scene '{scene}': no {path} (scenes: {', '.join(sorted(os.listdir(SCENES)))})")
    return path


def deep_merge(base, over):
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            out[k] = deep_merge(base[k], v) if k in base else v
        return out
    return over


def merged(base_file, scene, name):
    """base_file with config/scenes/<scene>/<name> merged over it (path to a temporary file if anything changed)."""
    over_file = os.path.join(scene_dir(scene), name)
    if not os.path.exists(over_file):
        return base_file
    with open(base_file) as f:
        base = yaml.safe_load(f)
    with open(over_file) as f:
        over = yaml.safe_load(f) or {}
    if not over:
        return base_file
    tag = os.path.basename(os.path.dirname(base_file))
    out = os.path.join(tempfile.gettempdir(), f'marslab_{scene}_{tag}_{os.path.basename(base_file)}')
    with open(out, 'w') as f:
        yaml.safe_dump(deep_merge(base, over), f, sort_keys=False)
    return out


def routes(scene):
    path = os.path.join(scene_dir(scene), 'routes.yaml')
    if not os.path.exists(path):
        raise RuntimeError(f'scene {scene} has no routes.yaml')
    with open(path) as f:
        return yaml.safe_load(f)
