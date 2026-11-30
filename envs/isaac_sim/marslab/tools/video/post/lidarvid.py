# Sensor view: each rover's LiDAR keyframe scan (360 deg, own frame, 3-D perspective, coloured by height), side by side.
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
d = np.load('c7/kf_c7.npz'); R = ['rover', 'rover2', 'rover3']
S = {r: np.split(d[f'{r}_pts'], np.cumsum(d[f'{r}_n'])[:-1]) for r in R}
n = min(len(S[r]) for r in R)
for k in range(n):
    fig = plt.figure(figsize=(15, 5.2), dpi=90); fig.patch.set_facecolor('#111')
    for j, r in enumerate(R):
        p = S[r][k]; p = p[np.hypot(p[:, 0], p[:, 1]) < 22]
        ax = fig.add_subplot(1, 3, j + 1, projection='3d'); ax.set_facecolor('#111')
        ax.scatter(p[:, 0], p[:, 1], p[:, 2], c=np.clip(p[:, 2], -3.5, 1.5), cmap='turbo', s=1.2, linewidths=0)
        ax.scatter([0], [0], [0], c='w', s=30, marker='^')
        ax.set_xlim(-22, 22); ax.set_ylim(-22, 22); ax.set_zlim(-4, 3); ax.view_init(elev=32, azim=-160)
        ax.set_box_aspect((1, 1, 0.3), zoom=1.9); ax.set_axis_off()
        ax.set_title(f'{r} LiDAR (360°, 22 m)  t={d[r+"_t"][k]:.0f} s', color='w', fontsize=11)
    plt.subplots_adjust(0, 0, 1, 0.93, 0, 0)
    fig.savefig(f'viz/lidar/f{k:04d}.png', facecolor=fig.get_facecolor()); plt.close(fig)
print('frames', n)
