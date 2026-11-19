#!/usr/bin/env python3
"""Join runs/cap/map_*.png and cam_*.png side by side and encode an mp4 (needs ffmpeg)."""
import glob, os, subprocess, sys
from PIL import Image
cap, out = sys.argv[1], sys.argv[2]
sbs = os.path.join(cap, 'sbs'); os.makedirs(sbs, exist_ok=True); n = 0
for m in sorted(glob.glob(os.path.join(cap, 'map_*.png'))):
    c = m.replace('map_', 'cam_')
    mi = Image.open(m).convert('RGB'); mi = mi.resize((880, int(mi.height * 880 / mi.width)))
    ci = Image.open(c).convert('RGB') if os.path.exists(c) else Image.new('RGB', (640, 480))
    ci = ci.resize((int(ci.width * mi.height / ci.height), mi.height))
    o = Image.new('RGB', ((mi.width + ci.width) // 2 * 2, mi.height // 2 * 2), 'white')
    o.paste(mi, (0, 0)); o.paste(ci, (mi.width, 0)); o.save(os.path.join(sbs, 'f_%04d.png' % n)); n += 1
subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-framerate', '6', '-i', os.path.join(sbs, 'f_%04d.png'),
                '-vf', 'scale=1600:-2,format=yuv420p', '-c:v', 'libx264', '-crf', '23', out], check=True)
print(n, 'frames ->', out)
