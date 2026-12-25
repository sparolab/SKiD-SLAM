# Used by nodes/gsat_travel.py when GSAT's compiled voxel op is not built.
"""Pure-PyTorch hard voxelization with the same contract as mmdet3d's hard_voxelize (voxel_op), for machines
without nvcc: points are taken in order, voxels are numbered by first appearance (at most max_voxels), each
keeps its first max_points points; coors are (z, y, x)."""
import torch


def hard_voxelize(points, voxels, coors, num_points_per_voxel, voxel_size, coors_range, max_points, max_voxels,
                  ndim=3, deterministic=True):
    dev = points.device
    vs = torch.as_tensor(voxel_size, dtype=points.dtype, device=dev)
    lo = torch.as_tensor(coors_range[:3], dtype=points.dtype, device=dev)
    hi = torch.as_tensor(coors_range[3:], dtype=points.dtype, device=dev)
    grid = torch.round((hi - lo) / vs).long()
    c = torch.floor((points[:, :3] - lo) / vs).long()
    valid = ((c >= 0) & (c < grid)).all(1)
    pidx = torch.nonzero(valid).squeeze(1)
    if pidx.numel() == 0:
        return 0
    c = c[valid]
    key = (c[:, 2] * grid[1] + c[:, 1]) * grid[0] + c[:, 0]
    uk, inv = torch.unique(key, return_inverse=True)
    n = inv.numel()
    order_pts = torch.arange(n, device=dev)
    first = torch.full((uk.numel(),), n, dtype=torch.long, device=dev).scatter_reduce(0, inv, order_pts, 'amin')
    rank = torch.empty_like(first)
    rank[torch.argsort(first)] = torch.arange(first.numel(), device=dev)
    vid = rank[inv]                                   # voxel id by first appearance
    s = torch.argsort(vid * n + order_pts)            # points grouped by voxel, original order inside
    vid_s = vid[s]
    pos = torch.arange(n, device=dev) - torch.searchsorted(vid_s, vid_s, right=False)
    m = (vid_s < max_voxels) & (pos < max_points)
    voxels[vid_s[m], pos[m]] = points[pidx[s[m]]]
    nv = int(min(first.numel(), max_voxels))
    cz = torch.zeros((first.numel(), 3), dtype=coors.dtype, device=dev)
    cz[vid] = torch.stack([c[:, 2], c[:, 1], c[:, 0]], 1).to(coors.dtype)
    coors[:nv] = cz[:nv]
    cnt = torch.bincount(vid, minlength=first.numel()).clamp(max=max_points)
    num_points_per_voxel[:nv] = cnt[:nv].to(num_points_per_voxel.dtype)
    return nv
