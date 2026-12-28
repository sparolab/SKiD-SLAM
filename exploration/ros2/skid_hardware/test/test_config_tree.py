# share/skid_hardware/config has the same files, with the same contents, as the ROS 1 package's config/.
import filecmp
import os
from pathlib import Path


def _files(root):
    return sorted(str(p.relative_to(root)) for p in Path(root).rglob('*') if p.is_file())


def test_installed_config_matches_ros1():
    ros1 = os.environ['SKID_HARDWARE_ROS1_CONFIG']
    installed = os.environ['SKID_HARDWARE_INSTALLED_CONFIG']
    assert os.path.isdir(installed), f'{installed} is not installed (build and install before testing)'
    files = _files(ros1)
    assert files, f'{ros1} is empty'
    assert _files(installed) == files
    for name in files:
        assert filecmp.cmp(os.path.join(ros1, name), os.path.join(installed, name), shallow=False), name


def test_installed_coop_tree_has_what_the_coop_files_name():
    """share/skid_hardware/exploration: config/ again, and every file a config/coop/<platform>.yaml names by a relative
    path is there, at that path, with the repository's contents."""
    import re
    repo, tree = os.environ['SKID_HARDWARE_REPO_EXPLORATION'], os.environ['SKID_HARDWARE_INSTALLED_TREE']
    sub = os.path.join('envs', 'common', 'ros1', 'skid_hardware', 'config')
    files = _files(os.path.join(repo, sub))
    assert _files(os.path.join(tree, sub)) == files
    for name in files:
        assert filecmp.cmp(os.path.join(repo, sub, name), os.path.join(tree, sub, name), shallow=False), name
    coop = os.path.join(sub, 'coop')
    named = 0
    for name in sorted(os.listdir(os.path.join(repo, coop))):
        with open(os.path.join(repo, coop, name)) as f:
            for line in f:
                m = re.match(r'^(planner_config|art_launch|art_planner|art_patch):\s*(\S+)', line)
                if not m:
                    continue
                named += 1
                there = os.path.normpath(os.path.join(tree, coop, m.group(2)))
                here = os.path.normpath(os.path.join(repo, coop, m.group(2)))
                assert there.startswith(os.path.normpath(tree) + os.sep), (name, m.group(2), 'leaves the installed tree')
                assert os.path.isfile(there), (name, m.group(2))
                assert filecmp.cmp(here, there, shallow=False), (name, m.group(2))
    assert named >= 5
