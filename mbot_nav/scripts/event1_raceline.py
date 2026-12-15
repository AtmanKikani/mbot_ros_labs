#!/usr/bin/env python3
"""Offline racing line for the Event 1 speed run.

Finds the fastest path around the six cones (same cone order as the announced path) for this robot:
  - the path is a quintic B-spline; its control points, start heading and end point are optimised;
  - time comes from a speed profile limited by each wheel's top speed (scaled with battery voltage),
    lateral acceleration, per-wheel acceleration from turn-rate changes, and acceleration / braking;
  - clearance is the distance from each cone to the robot's real outline (body + wheels, with the tail that
    swings wide), not to a circle;
  - the robot stops within --end-radius of Start and within --end-heading of its start heading (rules: 20 cm, 45 deg).

  python3 event1_raceline.py --clearance 0.06 --cone-radius 0.035 --vbatt 10.8 --out /path/line.csv

Output CSV: x,y,theta,kappa,v_ref every ~2 cm, in the odometry frame: origin at Start, +x along the first leg of
the announced path. theta of the first row is the heading the robot must be placed at.
"""
import argparse
import os

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize

FT = 0.3048
CONES = np.array([(x, y) for y in (1, 3) for x in (1, 3, 5)], float) * FT
WALL = np.array([-1.0, 7.0, -1.0, 5.0]) * FT                 # xmin xmax ymin ymax, wall centre lines
B = 0.08695                                                  # half wheel separation (firmware DIFF_BASE_RADIUS)
# Robot outline about the axle midpoint (x forward): chassis mesh and wheels, mbot_description
BOXES = [(-0.126, 0.054, -0.083, 0.083), (-0.042, 0.042, -0.100, 0.100)]
V_TOP = (0.652, 0.619)                                       # measured wheel top speed L, R at 9.45 V loaded
K = 5                                                        # spline degree


def wheel_limits(a):
    kv = (a.vbatt - 1.0) / (9.45 - 1.0)
    return a.margin * kv * V_TOP[0], a.margin * kv * V_TOP[1]


def box_distance(px, py, box):
    """Signed distance from points in the robot frame to a box (negative inside)."""
    dx = np.maximum(box[0] - px, px - box[1])
    dy = np.maximum(box[2] - py, py - box[3])
    return np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)


def outline_distance(x, y, th, pts):
    """Distance from each point to the robot outline at each pose: array [pose, point]."""
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    dx, dy = pts[None, :, 0] - x[:, None], pts[None, :, 1] - y[:, None]
    px, py = c * dx + s * dy, -s * dx + c * dy
    return np.min([box_distance(px, py, b) for b in BOXES], axis=0)


def wall_distance(x, y, th, half=0.03):
    c, s = np.cos(th), np.sin(th)
    d = np.full(len(x), np.inf)
    for x0, x1, y0, y1 in BOXES:
        for cx, cy in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
            X, Y = x + c * cx - s * cy, y + s * cx + c * cy
            d = np.minimum.reduce([d, X - WALL[0] - half, WALL[1] - half - X, Y - WALL[2] - half, WALL[3] - half - Y])
    return d


def speed_profile(ds, kappa, a):
    """Forward-backward pass. Returns v at the nodes and the total time."""
    vl, vr = wheel_limits(a)
    v = np.minimum(vl / np.maximum(np.abs(1 - B * kappa), 1e-6), vr / np.maximum(np.abs(1 + B * kappa), 1e-6))
    v = np.minimum(v, np.sqrt(a.a_lat / np.maximum(np.abs(kappa), 1e-6)))
    v = np.minimum(v, a.w_max / np.maximum(np.abs(kappa), 1e-6))
    dk = np.abs(np.gradient(kappa, np.concatenate(([0], np.cumsum(ds)))))
    v = np.minimum(v, np.sqrt(a.a_yaw / np.maximum(dk, 1e-6)))     # dw/dt = v^2 dkappa/ds
    v = v.tolist()
    v[0] = v[-1] = 0.0
    d = ds.tolist()
    for i in range(len(d)):
        v[i + 1] = min(v[i + 1], (v[i] ** 2 + 2 * a.a_acc * d[i]) ** 0.5)
    for i in range(len(d) - 1, -1, -1):
        v[i] = min(v[i], (v[i + 1] ** 2 + 2 * a.a_dec * d[i]) ** 0.5)
    v = np.array(v)
    return v, float(np.sum(2 * ds / np.maximum(v[1:] + v[:-1], 1e-3)))


class Line:
    def __init__(self, n_ctrl, n_s=220):
        knots = np.concatenate((np.zeros(K), np.linspace(0, 1, n_ctrl - K + 1), np.ones(K)))
        u = np.linspace(0, 1, n_s)
        eye = np.eye(n_ctrl)
        self.n, self.knots, self.u = n_ctrl, knots, u
        self.M = [np.column_stack([BSpline(knots, e, K).derivative(d)(u) if d else BSpline(knots, e, K)(u)
                                   for e in eye]) for d in range(3)]

    def geometry(self, q):
        c = q.reshape(2, -1)
        (x, y), (x1, y1), (x2, y2) = [(M @ c[0], M @ c[1]) for M in self.M]
        sp = np.maximum(np.hypot(x1, y1), 1e-6)
        return x, y, np.unwrap(np.arctan2(y1, x1)), (x1 * y2 - y1 * x2) / sp ** 3, np.hypot(np.diff(x), np.diff(y))


def initial_guess(line, r):
    """Taut line around the cones at radius r, in the announced cone order."""
    c = CONES / FT
    arcs = [(c[0], -110, -10), (c[1], 170, 10), (c[2], -170, 0), (c[5], 0, 90), (c[3], 90, 190)]
    pts = [np.zeros(2)]
    for cen, a0, a1 in arcs:
        for ang in np.radians(np.linspace(a0, a1, 12)):
            pts.append(cen * FT + r * np.array([np.cos(ang), np.sin(ang)]))
    pts.append(np.array([0.0, 0.05]))
    pts = np.array(pts)
    s = np.concatenate(([0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))))
    q = np.column_stack([np.interp(line.u * s[-1], s, pts[:, i]) for i in (0, 1)])
    return np.linalg.lstsq(line.M[0], q, rcond=None)[0].T.ravel()


def solve(a, verbose=True):
    line = Line(a.ctrl)
    need = a.cone_radius + np.array(a.clearance)
    best = None

    def cons(q):
        x, y, th, _, _ = line.geometry(q)
        d = outline_distance(x, y, th, CONES)
        # softened minimum over each block of the path, so the constraint is smooth enough for SLSQP
        blocks = [np.min(b, axis=0) for b in np.array_split(d, 11)]
        end = a.end_radius - np.hypot(x[-1], y[-1])
        # the end heading is compared modulo a full turn: the loop turns the robot by about +360 deg
        dth = th[-1] - th[0] - 2 * np.pi
        head = [a.end_heading - dth, a.end_heading + dth]
        start = [] if a.start_heading is None else [0.03 - abs(th[0] - a.start_heading)]
        return np.concatenate([(np.array(blocks) - need).ravel() * 10, [np.min(wall_distance(x, y, th)) * 10 - 0.5],
                               [end * 10], head, start])

    def cost(q):
        _, _, _, k, ds = line.geometry(q)
        return speed_profile(ds, k, a)[1] + 2e-5 * np.sum(np.diff(k) ** 2)

    c_eq = {'type': 'eq', 'fun': lambda q: np.array([q[0], q[a.ctrl]]) * 10}
    for r0 in a.guess:
        q = initial_guess(line, r0)
        for it in (60, 120):
            res = minimize(cost, q, method='SLSQP', constraints=[c_eq, {'type': 'ineq', 'fun': cons}],
                           options=dict(maxiter=it, ftol=1e-4))
            q = res.x
        viol = -min(0.0, cons(q).min())
        if verbose:
            print(f'  guess radius {r0:.2f}: {cost(q):.2f} s, worst constraint violation {viol:.4f}')
        if viol < 0.02 and (best is None or cost(q) < best[0]):
            best = (cost(q), q)
    return (line, best[1]) if best else (line, None)


def report(line, q, a):
    fine = Line(a.ctrl, 1500)
    x, y, th, k, ds = fine.geometry(q)
    v, T = speed_profile(ds, k, a)
    d = outline_distance(x, y, th, CONES).min(axis=0) - a.cone_radius
    vl, vr = wheel_limits(a)
    out = dict(T=T, length=ds.sum(), clear=d.min(), v_mean=ds.sum() / T, v_max=v.max(), w_max=np.abs(v * k).max(),
               k_max=np.abs(k).max(), a_lat=(v * v * np.abs(k)).max(), start=np.degrees(th[0]),
               end_dist=np.hypot(x[-1], y[-1]), end_turn=np.degrees(th[-1] - th[0]) - 360, wall=wall_distance(x, y, th).min(),
               vl=vl, vr=vr, per_cone=d)
    return out, (x, y, th, k, v, ds)


def add_args(ap):
    ap.add_argument('--clearance', type=float, nargs='+', default=[0.06],
                    help='m, robot outline to cone edge: one value, or six (bottom L M R, top L M R)')
    ap.add_argument('--cone-radius', type=float, default=0.035, help='m, half width of the cone at its widest (base)')
    ap.add_argument('--vbatt', type=float, default=10.8, help='V under load (about 0.25 below idle)')
    ap.add_argument('--margin', type=float, default=0.92, help='fraction of wheel top speed used')
    ap.add_argument('--a-acc', type=float, default=1.5)
    ap.add_argument('--a-dec', type=float, default=1.5)
    ap.add_argument('--a-lat', type=float, default=1.5)
    ap.add_argument('--a-yaw', type=float, default=12.0, help='rad/s^2')
    ap.add_argument('--w-max', type=float, default=3.5, help='rad/s (the gyro clips at 4.36)')
    ap.add_argument('--start-heading', type=float, default=None, help='deg; default: free (optimised)')
    ap.add_argument('--end-radius', type=float, default=0.02, help='m, how far from Start it may stop (rules: 0.20)')
    ap.add_argument('--end-heading', type=float, default=5, help='deg off the start heading (rules: 45)')
    ap.add_argument('--ctrl', type=int, default=22)
    ap.add_argument('--guess', type=float, nargs='+', default=[0.17, 0.21])


def finish_args(a):
    a.end_heading = np.radians(a.end_heading)
    if len(a.clearance) not in (1, 6):
        raise SystemExit('--clearance takes 1 or 6 values')
    if a.start_heading is not None:
        a.start_heading = np.radians(a.start_heading)
    return a


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_args(ap)
    ap.add_argument('--out', help='CSV file to write')
    ap.add_argument('--plot', help='PNG file to write')
    a = finish_args(ap.parse_args())
    line, q = solve(a)
    if q is None:
        raise SystemExit('no line satisfies the constraints; loosen --clearance or --end-heading')
    o, (x, y, th, k, v, ds) = report(line, q, a)
    print(f"time {o['T']:.2f} s | length {o['length']:.2f} m | mean {o['v_mean']:.2f}, peak {o['v_max']:.2f} m/s | "
          f"wheel limits L {o['vl']:.3f} R {o['vr']:.3f} | clearance {o['clear']*100:.1f} cm | wall {o['wall']*100:.0f} cm\n"
          f"start heading {o['start']:+.0f} deg | stops {o['end_dist']*100:.0f} cm from Start, {o['end_turn']:+.0f} deg off | "
          f"max turn rate {o['w_max']:.1f} rad/s, tightest radius {100/o['k_max']:.0f} cm, lateral {o['a_lat']:.2f} m/s^2")
    if a.out:
        s = np.concatenate(([0], np.cumsum(ds)))
        g = np.linspace(0, s[-1], int(np.ceil(s[-1] / 0.02)) + 1)
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        np.savetxt(a.out, np.column_stack([np.interp(g, s, f) for f in (x, y, th, k, v)]), delimiter=',',
                   header='x,y,theta,kappa,v_ref', comments='', fmt='%.5f')
        print('wrote', a.out)
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 6.5))
        for i in range(0, len(x), 60):
            c, sn = np.cos(th[i]), np.sin(th[i])
            for x0, x1, y0, y1 in BOXES:
                bx, by = np.array([x0, x1, x1, x0, x0]), np.array([y0, y0, y1, y1, y0])
                ax.plot(x[i] + c * bx - sn * by, y[i] + sn * bx + c * by, color='0.8', lw=0.6, zorder=1)
        pts = np.array([(0, 0), (2, 0), (2, 2), (4, 2), (4, 0), (6, 0), (6, 4), (0, 4), (0, 0)]) * FT
        ax.plot(*pts.T, '--', color='0.55', lw=1, label='announced path')
        sc = ax.scatter(x, y, c=v, s=5, cmap='viridis', zorder=3)
        for c in CONES:
            ax.add_patch(plt.Circle(c, a.cone_radius, color='#e8710a', zorder=2))
        ax.add_patch(plt.Rectangle((WALL[0], WALL[2]), WALL[1] - WALL[0], WALL[3] - WALL[2], fill=False, lw=4))
        fig.colorbar(sc, label='speed (m/s)', shrink=0.8)
        ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='upper right')
        ax.set_title(f"{o['T']:.1f} s, {o['length']:.2f} m, {o['clear']*100:.1f} cm from cones (radius {a.cone_radius*100:.0f} cm)")
        fig.savefig(a.plot, dpi=110, bbox_inches='tight')


if __name__ == '__main__':
    main()
