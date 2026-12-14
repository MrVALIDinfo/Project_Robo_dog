"""Картинка всех столов: print/bambu/plates.png (вид сверху-сбоку, стол 256×256)."""
import os, glob, json, numpy as np, trimesh, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../print/bambu'))
info = json.load(open(os.path.join(OUT, 'plates.json')))
files = [p['файл'] for p in info['plates']]
fig = plt.figure(figsize=(18, 11))
L = np.array([0.4, -0.6, 0.7]); L /= np.linalg.norm(L)
for i, fn in enumerate(files):
    sc = trimesh.load(os.path.join(OUT, fn), force='scene')
    ax = fig.add_subplot(2, 3, i + 1, projection='3d')
    col = (0.95, 0.75, 0.1) if 'zheltye' in fn else (0.35, 0.55, 0.9)
    for g in sc.dump():
        sh = 0.35 + 0.65 * np.clip(g.face_normals @ L, 0, 1)
        fc = np.c_[np.outer(sh, col), np.ones(len(sh))]
        ax.add_collection3d(Poly3DCollection(g.triangles, facecolors=fc, linewidths=0))
    ax.add_collection3d(Poly3DCollection([[(0, 0, 0), (256, 0, 0), (256, 256, 0), (0, 256, 0)]], facecolors=(0.85, 0.85, 0.85, 0.5), edgecolors='k'))
    ax.set_xlim(0, 256); ax.set_ylim(0, 256); ax.set_zlim(0, 160); ax.set_box_aspect((1, 1, 0.62)); ax.view_init(38, -60); ax.axis('off')
    p = info['plates'][i]
    ax.set_title(f"{fn}  ·  {p['деталей']} дет. · ~{p['г']} г", fontsize=11)
plt.tight_layout(); plt.savefig(os.path.join(OUT, 'plates.png'), dpi=75)
print('ok')
