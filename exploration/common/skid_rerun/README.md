# skid_rerun (no ROS)

The parts of the [Rerun](https://rerun.io) viewer that need no ROS: `python/skid_rerun` with frames, the TF tree, the
placing of the team's maps, robot models, markers, grids, colours and the screen layout. The node and its description are in
[`ros1/skid_rerun`](../../ros1/skid_rerun/README.md), whose `python` folder is a link to the one here.

It needs numpy; the layout also needs `rerun-sdk`.

Tests, on any machine with pytest and numpy (the layout test is skipped without `rerun-sdk`):

```bash
cd exploration/common/skid_rerun && python3 -m pytest test
```
