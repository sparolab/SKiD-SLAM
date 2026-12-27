# city.json: origin, licence, accuracy

**Data:** the City Block recording of the [HERCULES dataset](https://huggingface.co/datasets/GeorgiaTech/HERCULES) (GeorgiaTech),
released under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
Authors: Sandilya Sai Garimella, Daniel Chase Butterfield, Sean Wilson, Lu Gan. Paper: *HERCULES: An Open-Source Simulation Framework
for Heterogeneous Multi-Robot SLAM, Collaborative Perception, and Exploration*, 2026, [arXiv:2606.22756](https://arxiv.org/abs/2606.22756). Please cite it when you use this map.

**Modified:** rebuilt as boxes and cylinders from the LiDAR recording of the two Huskies and their recorded poses. It holds no scan, picture, mesh or
texture of the original scene, and the object labels of the recording were removed. Added by us: the low border around the block (kind `border`), the filling behind walls (`building_fill`), the start poses and the anchor.
The authors of the dataset do not endorse this map. This file is available under CC BY 4.0 too; the rest of the repository has its own licence.

**Accuracy:** measured on 340 scans that were not used for building it, 8.66 million rays up to 100 m on surfaces the map was built from, without our border.

| | measured | limit, set before | |
|---|---|---|---|
| ranges, all: median error | 0.018 m | 0.10 m | kept |
| ranges, all: share within 0.30 m | **85.9 %** | 90 % | **missed** |
| points more than 0.30 m above the ground: median error | 0.055 m | 0.15 m | kept |
| the same: share within 0.50 m | 85.5 % | 80 % | kept |

The largest errors are at small and slender things: objects, vehicles, umbrellas, trees and lamps are only roughly right. Do not use the map as a reference for the original scene.
