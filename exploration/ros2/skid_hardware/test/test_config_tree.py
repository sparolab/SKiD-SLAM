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
