#!/usr/bin/env python3
"""Draws <run folder>/map_clean.pgm (Event 2) or map.pgm with the start and the tags into map.png:  map_picture.py <run folder>"""
import csv, math, os, sys
import cv2, numpy as np
D = sys.argv[1]; C = os.path.join(D, "map_clean.pgm"); M = cv2.imread(C if os.path.exists(C) else os.path.join(D, "map.pgm"), cv2.IMREAD_GRAYSCALE); Y = {k.strip(): v for k, v in (l.split(":", 1) for l in open(os.path.join(D, "map.yaml")) if ":" in l)}
res = float(Y["resolution"]); ox, oy = (float(v) for v in Y["origin"].strip(" []\n").split(",")[:2]); H = M.shape[0]; w = np.argwhere(M < 90)
a, b = np.maximum(w.min(0) - 12, 0), np.minimum(w.max(0) + 13, M.shape); S = max(2, int(1400 / max(b - a))); P = cv2.cvtColor(cv2.resize(M[a[0]:b[0], a[1]:b[1]], None, fx=S, fy=S, interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
px = lambda x, y: (int(((x - ox) / res - a[1]) * S), int((H - (y - oy) / res - a[0]) * S))
cv2.arrowedLine(P, px(0, 0), px(.2, 0), (0, 160, 0), 4, tipLength=.4); cv2.circle(P, px(0, 0), 8, (0, 160, 0), -1); cv2.putText(P, "Start", px(.02, .06), 0, .9, (0, 130, 0), 2)
t = os.path.join(D, "tags.csv")
for r in csv.DictReader(open(t)) if os.path.exists(t) else []:
    x, y, h = (float(r[k]) for k in ("x", "y", "yaw")); cv2.circle(P, px(x, y), 9, (0, 0, 220), -1); q = px(x + .13 * math.cos(h), y + .13 * math.sin(h)); cv2.putText(P, r["id"], (q[0] - 10, q[1] + 10), 0, 1.2, (0, 0, 220), 3)
out = os.path.join(D, "map.png"); cv2.imwrite(out, P); print("map picture:", out)
