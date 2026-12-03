#!/usr/bin/env python3
"""Compare saved occupancy maps (map_saver .pgm/.yaml) against a reference map.
Usage: compare_maps.py <out.png> <reference.yaml> <map1.yaml> [map2.yaml ...]
Metrics (on the reference's footprint, at each map's own resolution):
  precision = fraction of our occupied cells within `tol` m of a reference wall
  recall    = fraction of reference wall cells within `tol` m of one of our occupied cells
"""
import sys, os, yaml, numpy as np
from PIL import Image
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt

def load(y):
    m = yaml.safe_load(open(y)); img = np.array(Image.open(os.path.join(os.path.dirname(y), m["image"])))
    occ = img < 50; free = img > 250                     # trinary map_saver output: 0 occ, 254 free, 205 unknown
    return m, img, np.flipud(occ), np.flipud(free)       # flip so row 0 = min y

def cells_xy(m, mask):
    r, c = np.nonzero(mask); res = m["resolution"]; ox, oy = m["origin"][:2]
    return ox + (c + .5) * res, oy + (r + .5) * res

def nearest(m_ref, occ_ref, x, y):
    d = distance_transform_edt(~occ_ref) * m_ref["resolution"]
    res = m_ref["resolution"]; ox, oy = m_ref["origin"][:2]
    c = ((x - ox) / res).astype(int); r = ((y - oy) / res).astype(int)
    ok = (r >= 0) & (r < d.shape[0]) & (c >= 0) & (c < d.shape[1])
    out = np.full(x.shape, np.inf); out[ok] = d[r[ok], c[ok]]; return out

out, ref_y, maps = sys.argv[1], sys.argv[2], sys.argv[3:]
mr, _, occ_r, free_r = load(ref_y); tol = 0.05
rx, ry = cells_xy(mr, occ_r)
xlim = (rx.min() - .3, rx.max() + .3); ylim = (ry.min() - .3, ry.max() + .3)
fig, axs = plt.subplots(1, len(maps), figsize=(6 * len(maps), 6), squeeze=False)
for ax, y in zip(axs[0], maps):
    m, img, occ, free = load(y); x_o, y_o = cells_xy(m, occ)
    inside = (x_o > xlim[0]) & (x_o < xlim[1]) & (y_o > ylim[0]) & (y_o < ylim[1])
    prec = np.mean(nearest(mr, occ_r, x_o[inside], y_o[inside]) <= tol)
    rec = np.mean(nearest(m, occ, rx, ry) <= tol)
    name = os.path.splitext(os.path.basename(y))[0]
    print(f"{name:28s} occupied cells {inside.sum():5d} | precision {prec:5.1%} | recall {rec:5.1%}  (tol {tol*100:.0f} cm)")
    res = m["resolution"]; ox, oy = m["origin"][:2]; h, w = img.shape
    ax.imshow(img, cmap="gray", extent=[ox, ox + w * res, oy, oy + h * res], vmin=0, vmax=255)
    ax.scatter(rx[::3], ry[::3], s=.3, c="tab:red", alpha=.5, label="reference walls")
    ax.set_xlim(xlim); ax.set_ylim(ylim); ax.set_aspect("equal")
    ax.set_title(f"{name}\nprecision {prec:.0%}, recall {rec:.0%} (±{tol*100:.0f} cm)"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
axs[0][0].legend(loc="lower right", markerscale=20)
fig.tight_layout(); fig.savefig(out, dpi=130); print("wrote", out)
