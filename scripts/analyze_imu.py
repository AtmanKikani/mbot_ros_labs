#!/usr/bin/env python3
"""
Analyse sessions recorded by imu_calibration.py.

  python3 analyze_imu.py <session_dir> [<session_dir> ...] [--out DIR]

Give it the static, spin and straight sessions together: the gyro scale factor found in
the spin trials is applied when the straights are re-integrated with gyro heading.

Writes summary.txt and plots/ into --out (default: the first session folder if only one
is given, else ~/mbot_ros_labs/Competition/imu_cal/analysis_<time>/).

Sections:
  1. Message rates and timing (/imu, /odom, /gyrodom, /motor_vel, /encoders): receive and
     header-stamp intervals, duplicated stamps, stale IMU samples, gaps.
  2. Static: gyro/accel bias and white noise, Allan deviation (angle random walk, bias
     instability), spectra, bias drift, mounting tilt, heading drift of /gyrodom and of the
     BHI160 game-rotation-vector while still.
  3. Spins: per-trial heading change from the bias-corrected gyro, /odom, /gyrodom and the
     game rotation vector against the poster; least-squares scale factors; error vs rate.
  4. Straights: distance and heading errors of wheel odometry and of wheel distance + gyro
     heading against the tape; error vs braking; IMU accel vs wheel accel during braking.
  5. Numbers for the fusion filter (noise per sample, per radian, per metre).
"""
import argparse
import csv
import glob
import math
import os
from datetime import datetime

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import welch

GYRO_LIMIT = 4.36
OUT_ROOT = os.path.expanduser('~/mbot_ros_labs/Competition/imu_cal')
LOG = []


def say(s=''):
    print(s)
    LOG.append(s)


# ---- loading --------------------------------------------------------------------------
def load_stream(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        r = csv.reader(f)
        header = next(r)
        rows = list(r)
    if header == ['t_rx', 'event']:
        return [(float(t), e) for t, e in rows]
    arr = np.array(rows, dtype=float) if rows else np.zeros((0, len(header)))
    return {h: arr[:, i] for i, h in enumerate(header)}


def load_session(folder):
    trials = []
    path = os.path.join(folder, 'trials.csv')
    if not os.path.exists(path):
        return trials
    with open(path) as f:
        for row in csv.DictReader(f):
            name = row['trial']
            d = {}
            for k, v in row.items():
                try:
                    d[k] = float(v)
                except (TypeError, ValueError):
                    d[k] = v
            d['dir'] = os.path.join(folder, name)
            d['data'] = {s: load_stream(os.path.join(folder, name, f'{s}.csv'))
                         for s in ['imu', 'odom', 'gyrodom', 'motor_vel', 'encoders', 'battery', 'cmd', 'events',
                                   'mag', 'imu_rv']}
            trials.append(d)
    return trials


def events(trial):
    return {e: t for t, e in (trial['data']['events'] or [])}


def imu_unique(imu):
    """The firmware publishes /imu at 120 Hz from a 100 Hz loop snapshot, so some messages
    repeat the previous one (same stamp). Keep one per stamp, sorted."""
    st = imu['stamp']
    order = np.argsort(st, kind='stable')
    keep = np.r_[True, np.diff(st[order]) > 0]
    idx = order[keep]
    return {k: v[idx] for k, v in imu.items()}, int(len(st) - keep.sum())


def quat_yaw(d):
    return np.arctan2(2 * (d['qw'] * d['qz'] + d['qx'] * d['qy']), 1 - 2 * (d['qy'] ** 2 + d['qz'] ** 2))


def trapz(y, t):
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(t))) if len(y) > 1 else 0.0


def dedupe(d):
    """Keep one row per header stamp, sorted (some topics repeat the last snapshot)."""
    order = np.argsort(d['stamp'], kind='stable')
    keep = np.r_[True, np.diff(d['stamp'][order]) > 0]
    return {k: v[order[keep]] for k, v in d.items()}


def cumtrapz(y, t):
    out = np.zeros_like(y)
    if len(y) > 1:
        out[1:] = np.cumsum(0.5 * (y[1:] + y[:-1]) * np.diff(t))
    return out


def window_mean(t, y, t0, t1):
    m = (t >= t0) & (t <= t1)
    return (float(np.mean(y[m])), int(m.sum())) if m.any() else (float('nan'), 0)


def gyro_bias(trial, u, axis='gz'):
    """Mean gyro over the still windows before and after the motion (receive-time windows)."""
    ev = events(trial)
    vals = []
    if 'still_pre_start' in ev and 'move_start' in ev:
        vals.append(window_mean(u['t_rx'], u[axis], ev['still_pre_start'] + 0.5, ev['move_start']))
    if 'move_end' in ev and 'still_post_end' in ev:
        vals.append(window_mean(u['t_rx'], u[axis], ev['move_end'] + 1.5, ev['still_post_end']))
    vals = [v for v, n in vals if n > 20]
    return (float(np.mean(vals)) if vals else 0.0), vals


# ---- magnetometer ---------------------------------------------------------------------
def has_mag(tr):
    m = tr['data'].get('mag')
    return m is not None and len(m['t_rx']) > 10


def fit_mag_cal(trials):
    """Hard/soft-iron fit in the horizontal plane from the spin data: (x-c)^T S (x-c) = 1.
    Returns (c, W) with W = S^(1/2), so W (m - c) lies on the unit circle."""
    xs, ys = [], []
    for tr in trials:
        m = dedupe(tr['data']['mag'])
        xs.append(m['mx'])
        ys.append(m['my'])
    x, y = np.concatenate(xs), np.concatenate(ys)
    D = np.c_[x * x, x * y, y * y, x, y]
    p, *_ = np.linalg.lstsq(D, np.ones_like(x), rcond=None)
    M = np.array([[p[0], p[1] / 2], [p[1] / 2, p[2]]])
    try:
        c = -0.5 * np.linalg.solve(M, p[3:5])
        S = M / (1 + c @ M @ c)
        ev, evec = np.linalg.eigh(S)
        if np.all(ev > 0):
            W = evec @ np.diag(np.sqrt(ev)) @ evec.T
            radii = 1 / np.sqrt(ev)
            return c, W, radii, (x, y)
    except np.linalg.LinAlgError:
        pass
    # fallback: circle fit
    A = np.c_[2 * x, 2 * y, np.ones_like(x)]
    q, *_ = np.linalg.lstsq(A, x * x + y * y, rcond=None)
    r = math.sqrt(q[2] + q[0] ** 2 + q[1] ** 2)
    return np.array(q[:2]), np.eye(2) / r, np.array([r, r]), (x, y)


def mag_heading(m, cal):
    """Unwrapped heading of the horizontal field in the sensor frame (rad). Robot yaw change is
    -(this change) for a right-handed z-up sensor; the sign is checked against the gyro."""
    c, W = cal[0], cal[1]
    v = W @ np.vstack([m['mx'] - c[0], m['my'] - c[1]])
    return np.unwrap(np.arctan2(v[1], v[0]))


def mag_sign(trials, cal):
    """+1 or -1 so that sign * mag heading change follows the gyro (decided on the spins)."""
    num = 0.0
    for tr in trials:
        u, _ = imu_unique(tr['data']['imu'])
        m = dedupe(tr['data']['mag'])
        h = mag_heading(m, cal)
        g = np.interp(m['stamp'], u['stamp'], cumtrapz(u['gz'], u['stamp']))
        num += np.sum((h - h.mean()) * (g - g.mean()))
    return 1.0 if num >= 0 else -1.0


def mag_static(trial):
    m = dedupe(trial['data']['mag'])
    B = np.sqrt(m['mx'] ** 2 + m['my'] ** 2 + m['mz'] ** 2)
    say(f'Magnetometer: {len(m["mx"])} samples; mean (uT) [{m["mx"].mean():.1f}, {m["my"].mean():.1f}, '
        f'{m["mz"].mean():.1f}], |B| {B.mean():.1f} uT (Earth ~25-65 uT; MAG_2_UT scale is unverified)')
    say(f'  noise std (uT) x {m["mx"].std():.3f}, y {m["my"].std():.3f}, z {m["mz"].std():.3f}; '
        f'horizontal noise as heading: {math.degrees(np.hypot(m["mx"].std(), m["my"].std()) / max(np.hypot(m["mx"].mean(), m["my"].mean()), 1e-9)):.2f} deg (uncalibrated)')
    st, cnt = np.unique(m['status'], return_counts=True)
    say('  BHI160 mag status counts: ' + ', '.join(f'{int(s)}: {c}' for s, c in zip(st, cnt)))
    rv = trial['data'].get('imu_rv')
    if rv is not None and len(rv['t_rx']) > 10:
        r = dedupe(rv)
        y = np.unwrap(quat_yaw(r))
        say(f'  mag-fused rotation vector heading change while still: {math.degrees(y[-1] - y[0]):+.2f} deg')


def mag_spin_section(trials, rs, figdir):
    """Adds 'mag' and 'rv_mag' estimates to the spin results and reports compass deviation."""
    mt = [t for t in trials if has_mag(t)]
    if not mt:
        return None
    cal = fit_mag_cal(mt)
    sgn = mag_sign(mt, cal)
    say()
    say(f'Magnetometer calibration from {len(mt)} spins: centre (hard iron) [{cal[0][0]:+.2f}, {cal[0][1]:+.2f}] uT, '
        f'ellipse radii {cal[2][0]:.2f} / {cal[2][1]:.2f} uT (soft iron ratio {cal[2].max() / cal[2].min():.3f}); '
        f'heading sign {sgn:+.0f}')
    dev_all, hd_all = [], []
    by_name = {r['name']: r for r in rs}
    for tr in mt:
        name = os.path.basename(tr['dir'])
        u, _ = imu_unique(tr['data']['imu'])
        b, _ = gyro_bias(tr, u)
        m = dedupe(tr['data']['mag'])
        h = sgn * mag_heading(m, cal)
        r = by_name[name]
        r['mag'] = math.degrees(h[-1] - h[0])
        rv = tr['data'].get('imu_rv')
        if rv is not None and len(rv['t_rx']) > 10:
            q = dedupe(rv)
            y = np.unwrap(quat_yaw(q))
            r['rv_mag'] = math.degrees(y[-1] - y[0])
        # deviation: compass heading minus bias-corrected gyro heading, with the mean removed
        g = np.interp(m['stamp'], u['stamp'], cumtrapz(u['gz'] - b, u['stamp']))
        dev = h - g
        dev -= dev.mean()
        dev_all.append(dev)
        hd_all.append(np.mod(g + h[0], 2 * np.pi))
        r['mag_dev_rms'] = math.degrees(np.sqrt(np.mean(dev ** 2)))
        st = m['status']
        r['mag_status_min'] = float(st.min())
    dev = np.degrees(np.concatenate(dev_all))
    say(f'Compass deviation from the gyro during spins (mean removed per trial): RMS {np.sqrt(np.mean(dev ** 2)):.2f} deg, '
        f'max |{np.max(np.abs(dev)):.2f}| deg')
    say(f'{"trial":<22}{"truth":>9}{"mag":>9}{"magRV":>9}{"dev RMS":>9}{"min status":>11}')
    for tr in mt:
        r = by_name[os.path.basename(tr['dir'])]
        say(f'{r["name"]:<22}{r["truth"]:>9.1f}{r.get("mag", float("nan")):>9.2f}{r.get("rv_mag", float("nan")):>9.2f}'
            f'{r["mag_dev_rms"]:>9.2f}{r["mag_status_min"]:>11.0f}')
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    x, y = cal[3]
    axs[0].plot(x, y, '.', ms=1, alpha=0.4)
    th = np.linspace(0, 2 * np.pi, 200)
    ell = np.linalg.inv(cal[1]) @ np.vstack([np.cos(th), np.sin(th)])
    axs[0].plot(ell[0] + cal[0][0], ell[1] + cal[0][1], 'r-', lw=1, label='fit')
    axs[0].plot(*cal[0], 'r+', ms=12)
    axs[0].set_aspect('equal')
    axs[0].set_xlabel('mx (uT)')
    axs[0].set_ylabel('my (uT)')
    axs[0].legend()
    axs[0].set_title('horizontal field during spins', fontsize=9)
    for hd, dv in zip(hd_all, dev_all):
        axs[1].plot(np.degrees(hd), np.degrees(dv), '.', ms=1)
    axs[1].set_xlabel('heading (deg, gyro)')
    axs[1].set_ylabel('compass - gyro (deg, mean removed)')
    axs[1].set_title('compass deviation vs heading (after calibration)', fontsize=9)
    axs[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'mag_spins.png'), dpi=110)
    plt.close(fig)
    return cal, sgn


# ---- 1. rates -------------------------------------------------------------------------
def rate_stats(all_trials):
    say('=' * 78)
    say('1. MESSAGE RATES AND TIMING (all trials pooled)')
    say('=' * 78)
    pooled = {}
    stale_total = dup_total = imu_total = 0
    for tr in all_trials:
        for s in ['imu', 'odom', 'gyrodom', 'motor_vel', 'encoders', 'mag', 'imu_rv']:
            d = tr['data'][s]
            if d is None or len(d['t_rx']) < 3:
                continue
            p = pooled.setdefault(s, {'rx': [], 'st': [], 'dur': 0.0, 'n': 0})
            p['rx'].append(np.diff(d['t_rx']))
            p['dur'] += d['t_rx'][-1] - d['t_rx'][0]
            p['n'] += len(d['t_rx']) - 1
            if 'stamp' in d:
                u = d
                if s in ('mag', 'imu_rv'):
                    u = dedupe(d)
                if s == 'imu':
                    u, ndup = imu_unique(d)
                    dup_total += ndup
                    imu_total += len(d['stamp'])
                    g = np.stack([u[k] for k in ['gx', 'gy', 'gz', 'ax', 'ay', 'az']], axis=1)
                    stale_total += int(np.all(np.diff(g, axis=0) == 0, axis=1).sum())
                p['st'].append(np.diff(u['stamp']))
        if tr['data']['encoders'] is not None and len(tr['data']['encoders']['t_rx']):
            pooled.setdefault('_enc_dt', []).append(tr['data']['encoders']['delta_time_us'])
    say(f'{"topic":<11}{"rx Hz":>8}{"rx dt p50":>11}{"p99":>8}{"max":>8}{"stamp Hz":>10}{"st p50":>9}{"st max":>9}  (ms)')
    figs = []
    for s, p in pooled.items():
        if s.startswith('_'):
            continue
        rx = np.concatenate(p['rx']) * 1e3
        line = f'{s:<11}{p["n"] / p["dur"]:>8.1f}{np.median(rx):>11.1f}{np.percentile(rx, 99):>8.1f}{rx.max():>8.1f}'
        if p['st']:
            st = np.concatenate(p['st']) * 1e3
            st = st[st > 0]
            line += f'{1e3 / np.mean(st):>10.1f}{np.median(st):>9.1f}{st.max():>9.1f}'
        say(line)
        figs.append((s, rx, np.concatenate(p['st']) * 1e3 if p['st'] else None))
    if imu_total:
        say(f'/imu: {dup_total} of {imu_total} messages ({100 * dup_total / imu_total:.1f}%) repeat the '
            f'previous stamp (120 Hz publish of a 100 Hz snapshot). Dropped before analysis.')
        say(f'/imu: {stale_total} unique-stamp samples have all 6 values identical to the previous one '
            f'(stale BHI160 data).')
    if '_enc_dt' in pooled:
        e = np.concatenate(pooled['_enc_dt'])
        say(f'/encoders delta_time: median {np.median(e):.0f} us, min {e.min():.0f}, max {e.max():.0f} '
            f'(control loop period; 10000 expected)')
    if figs:
        fig, axs = plt.subplots(len(figs), 1, figsize=(9, 2.2 * len(figs)))
        axs = np.atleast_1d(axs)
        for ax, (s, rx, st) in zip(axs, figs):
            hi = np.percentile(rx, 99.5) * 1.3
            ax.hist(np.clip(rx, 0, hi), bins=120, alpha=0.6, label='receive dt')
            if st is not None:
                ax.hist(np.clip(st, 0, hi), bins=120, alpha=0.6, label='stamp dt')
            ax.set_yscale('log')
            ax.set_title(s, fontsize=9)
            ax.set_xlabel('ms')
            ax.legend(fontsize=7)
        fig.tight_layout()
        return fig
    return None


# ---- 2. static ------------------------------------------------------------------------
def allan(x, fs, n_pts=60):
    N = len(x)
    theta = np.cumsum(x) / fs
    ms = np.unique(np.logspace(0, np.log10(max(N // 3, 2)), n_pts).astype(int))
    taus, ad = [], []
    for m in ms:
        if 2 * m >= N:
            break
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        tau = m / fs
        taus.append(tau)
        ad.append(math.sqrt(np.sum(d ** 2) / (2 * tau ** 2 * (N - 2 * m))))
    return np.array(taus), np.array(ad)


def static_analysis(trial, figdir):
    say()
    say('=' * 78)
    say('2. STATIC (robot still)')
    say('=' * 78)
    u, _ = imu_unique(trial['data']['imu'])
    t = u['stamp'] - u['stamp'][0]
    dur = t[-1]
    # /imu samples arrive unevenly (the firmware's publish rate drops some 100 Hz snapshots), so
    # average them into even bins before Allan deviation / PSD, which assume even sampling.
    nat = len(t) / dur
    tb = 0.05 if nat < 60 else 0.02
    nb_ = int(dur / tb)
    idx = np.minimum((t / tb).astype(int), nb_ - 1)
    cnt = np.bincount(idx, minlength=nb_)
    fs = 1.0 / tb
    def binned(x):
        sm = np.bincount(idx, weights=x, minlength=nb_)
        y = np.full(nb_, np.nan)
        y[cnt > 0] = sm[cnt > 0] / cnt[cnt > 0]
        bad = np.isnan(y)
        if bad.any():
            y[bad] = np.interp(np.flatnonzero(bad), np.flatnonzero(~bad), y[~bad])
        return y
    say(f'Duration {dur:.0f} s, {len(t)} unique IMU samples ({nat:.1f} Hz average, uneven); '
        f'averaged into {tb * 1e3:.0f} ms bins for Allan/PSD ({100 * np.mean(cnt == 0):.1f}% empty bins interpolated)')
    say(f'{"axis":<5}{"mean":>12}{"std":>11}{"ARW/VRW":>22}{"bias instab.":>22}')
    res = {'fs': fs}
    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    for k in ['gx', 'gy', 'gz', 'ax', 'ay', 'az']:
        x = u[k]
        xb = binned(x)
        taus, ad = allan(xb - xb.mean(), fs)
        ok = ad > 0
        n1 = float(np.exp(np.interp(0.0, np.log(taus[ok]), np.log(ad[ok])))) \
            if ok.sum() > 1 and taus[ok][0] <= 1 <= taus[ok][-1] else float('nan')
        i = int(np.argmin(ad))
        bi = ad[i] / 0.664
        res[k] = dict(mean=float(x.mean()), std=float(x.std()), n1=n1, bi=bi, bi_tau=taus[i])
        if k[0] == 'g':
            say(f'{k:<5}{x.mean():>+12.6f}{x.std():>11.6f}  {n1:9.2e} rad/s/rtHz'
                f'  {bi:9.2e} rad/s @{taus[i]:.0f}s'
                f'   (= {math.degrees(n1) * 60:.3f} deg/rt-h, {math.degrees(bi) * 3600:.1f} deg/h)')
            axs[0, 0].loglog(taus, ad, label=k)
        else:
            say(f'{k:<5}{x.mean():>+12.4f}{x.std():>11.4f}  {n1:9.2e} m/s2/rtHz'
                f'  {bi:9.2e} m/s2 @{taus[i]:.0f}s')
            axs[0, 1].loglog(taus, ad, label=k)
    say('  (mean/std in rad/s or m/s^2; ARW = Allan deviation at tau = 1 s; bias instability = min/0.664)')
    g = np.array([res[k]['mean'] for k in ['ax', 'ay', 'az']])
    gn = np.linalg.norm(g)
    roll = math.degrees(math.atan2(g[1], g[2]))
    pitch = math.degrees(math.atan2(-g[0], math.hypot(g[1], g[2])))
    say(f'Accel mean vector {g.round(3)}  |g| = {gn:.3f} m/s^2 (9.81 expected); '
        f'tilt roll {roll:+.2f} deg, pitch {pitch:+.2f} deg (relative to the floor, if level)')
    # bias drift: 30 s block means
    gzb = binned(u['gz'])
    blk = max(int(30 * fs), 1)
    nb = len(gzb) // blk
    if nb >= 2:
        bm = gzb[:nb * blk].reshape(nb, blk).mean(axis=1)
        say(f'gz 30 s block means: min {bm.min():+.2e}, max {bm.max():+.2e}, range {np.ptp(bm):.2e} rad/s '
            f'(= {math.degrees(np.ptp(bm)) * 60:.2f} deg/min heading drift change)')
        axs[1, 1].plot((np.arange(nb) + 0.5) * 30, np.degrees(bm) * 60, 'o-', ms=3, label='gz 30 s mean (deg/min)')
    # heading drift of the integrators while still
    gz_int = math.degrees(trapz(u['gz'], t))
    rv = np.unwrap(quat_yaw(u))
    say(f'Heading change while still: raw gyro integral {gz_int:+.2f} deg; '
        f'game rotation vector {math.degrees(rv[-1] - rv[0]):+.2f} deg over {dur / 60:.1f} min')
    gd = trial['data']['gyrodom']
    if gd is not None and len(gd['yaw']) > 2:
        gy = np.unwrap(gd['yaw'])
        say(f'  /gyrodom heading change {math.degrees(gy[-1] - gy[0]):+.2f} deg; '
            f'/odom {math.degrees(np.unwrap(trial["data"]["odom"]["yaw"])[-1] - trial["data"]["odom"]["yaw"][0]):+.2f} deg')
    if has_mag(trial):
        mag_static(trial)
    axs[1, 1].plot(t, np.degrees(rv - rv[0]), label='game RV yaw (deg)')
    axs[1, 1].plot(t, np.degrees(cumtrapz(u['gz'], t)), label='raw gz integral (deg)')
    axs[1, 1].set_xlabel('s')
    axs[1, 1].legend(fontsize=7)
    axs[1, 1].set_title('drift while still', fontsize=9)
    for k in ['gz', 'az', 'ax']:
        xb = binned(u[k])
        f, p = welch(xb - xb.mean(), fs=fs, nperseg=min(4096, len(xb) // 4))
        axs[1, 0].semilogy(f, p, label=k)
    axs[1, 0].set_xlabel('Hz')
    axs[1, 0].set_title('PSD while still', fontsize=9)
    axs[1, 0].legend(fontsize=7)
    axs[0, 0].set_title('Allan deviation, gyro (rad/s)', fontsize=9)
    axs[0, 1].set_title('Allan deviation, accel (m/s^2)', fontsize=9)
    for a in axs[0]:
        a.set_xlabel('tau (s)')
        a.grid(True, which='both', alpha=0.3)
        a.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'static.png'), dpi=110)
    plt.close(fig)
    return res


# ---- 3. spins -------------------------------------------------------------------------
def spin_trial(tr, figdir):
    u, _ = imu_unique(tr['data']['imu'])
    od, gd = dedupe(tr['data']['odom']), dedupe(tr['data']['gyrodom'])
    b, bl = gyro_bias(tr, u)
    T = u['stamp'][-1] - u['stamp'][0]
    raw = float(trapz(u['gz'], u['stamp']))
    gyro = raw - b * T
    odom = float(np.unwrap(od['yaw'])[-1] - np.unwrap(od['yaw'])[0])
    gdy = np.unwrap(gd['yaw'])
    gdom = float(gdy[-1] - gdy[0]) - b * (gd['stamp'][-1] - gd['stamp'][0])
    rv = np.unwrap(quat_yaw(u))
    rvd = float(rv[-1] - rv[0])
    dp = tr['poster_end_deg'] - tr['poster_start_deg']
    truth = dp + 360.0 * round((math.degrees(odom) - dp) / 360.0)
    peak = float(np.max(np.abs(u['gz'])))
    r = dict(name=os.path.basename(tr['dir']), rate=tr['rate'], dirn=tr['direction'], truth=truth,
             gyro=math.degrees(gyro), gyro_raw=math.degrees(raw), odom=math.degrees(odom),
             gyrodom=math.degrees(gdom), rv=math.degrees(rvd), bias=b,
             bias_change=(bl[1] - bl[0]) if len(bl) == 2 else float('nan'), peak=peak,
             saturated=peak > 0.98 * GYRO_LIMIT)
    # plot
    t0 = u['stamp'][0]
    fig, axs = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    axs[0].plot(u['stamp'] - t0, u['gz'], lw=0.8, label='imu gz')
    axs[0].plot(od['stamp'] - t0, od['wz'], lw=0.8, label='odom wz (wheels)')
    c = tr['data']['cmd']
    if c is not None and len(c['t_rx']):
        off = np.median(u['t_rx'] - u['stamp'])
        axs[0].step(c['t_rx'] - off - t0, c['w'], where='post', lw=0.8, label='cmd w')
    axs[0].set_ylabel('rad/s')
    axs[0].legend(fontsize=7)
    g_cum = np.degrees(cumtrapz(u['gz'] - b, u['stamp']))
    o_cum = np.degrees(np.interp(u['stamp'], od['stamp'], np.unwrap(od['yaw']) - np.unwrap(od['yaw'])[0]))
    axs[1].plot(u['stamp'] - t0, o_cum - g_cum, label='odom - gyro (deg)')
    axs[1].plot(u['stamp'] - t0, np.degrees(rv - rv[0]) - g_cum, label='game RV - gyro (deg)')
    axs[1].axhline(r['odom'] - truth, ls='--', c='C0', lw=0.6)
    axs[1].set_xlabel('s')
    axs[1].legend(fontsize=7)
    axs[0].set_title(f'{r["name"]}: truth {truth:+.1f} deg, gyro {r["gyro"]:+.1f}, odom {r["odom"]:+.1f}', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, f'{r["name"]}.png'), dpi=100)
    plt.close(fig)
    return r


def ls_scale(truth, est):
    truth, est = np.asarray(truth), np.asarray(est)
    return float(np.sum(truth * est) / np.sum(est * est))


def spin_analysis(trials, figdir):
    say()
    say('=' * 78)
    say('3. SPINS (yaw poster)')
    say('=' * 78)
    rs = [spin_trial(tr, figdir) for tr in trials]
    say(f'{"trial":<22}{"truth":>9}{"gyro":>9}{"odom":>9}{"gyrodom":>9}{"gameRV":>9}'
        f'{"bias mrad/s":>13}{"peak":>6}')
    for r in rs:
        say(f'{r["name"]:<22}{r["truth"]:>9.1f}{r["gyro"]:>9.2f}{r["odom"]:>9.2f}{r["gyrodom"]:>9.2f}'
            f'{r["rv"]:>9.2f}{r["bias"] * 1e3:>13.3f}{r["peak"]:>6.2f}' + ('  SATURATED' if r['saturated'] else ''))
    truth = np.array([r['truth'] for r in rs])
    res = {'trials': rs}
    res['mag_cal'] = mag_spin_section(trials, rs, figdir)
    say()
    say(f'{"estimator":<22}{"err/turn mean":>15}{"std":>8}{"LS scale":>10}{"CCW":>9}{"CW":>9}'
        f'{"resid/turn after scale":>24}')
    keys = ['gyro', 'gyro_raw', 'odom', 'gyrodom', 'rv'] + [k for k in ('mag', 'rv_mag') if all(k in r for r in rs)]
    for k in keys:
        est = np.array([r[k] for r in rs])
        # error measured along the direction of rotation, so a scale error has the same sign CCW and CW
        e_turn = (est - truth) * np.sign(truth) / (np.abs(truth) / 360.0)
        s = ls_scale(truth, est)
        ccw = [i for i, r in enumerate(rs) if r['dirn'] > 0]
        cw = [i for i, r in enumerate(rs) if r['dirn'] < 0]
        s_ccw = ls_scale(truth[ccw], est[ccw]) if ccw else float('nan')
        s_cw = ls_scale(truth[cw], est[cw]) if cw else float('nan')
        resid = (s * est - truth) * np.sign(truth) / (np.abs(truth) / 360.0)
        res[k] = dict(scale=s, scale_ccw=s_ccw, scale_cw=s_cw, err_turn_mean=float(e_turn.mean()),
                      err_turn_std=float(e_turn.std(ddof=1)) if len(rs) > 1 else float('nan'),
                      resid_turn_std=float(resid.std(ddof=1)) if len(rs) > 1 else float('nan'))
        say(f'{k:<22}{e_turn.mean():>+15.2f}{res[k]["err_turn_std"]:>8.2f}{s:>10.5f}{s_ccw:>9.5f}'
            f'{s_cw:>9.5f}{res[k]["resid_turn_std"]:>24.2f}')
    say('  err/turn = deg per 360 deg turned, + = over-reads the rotation. mean = systematic (scale),')
    say('  std = random part. LS scale = multiply the estimate by this to match the poster.')
    say('  gyro = bias-corrected (still windows); gyro_raw = no bias correction; rv = BHI160 game rotation vector;')
    say('  mag = calibrated compass heading; rv_mag = BHI160 mag-fused rotation vector.')
    rates = sorted(set(r['rate'] for r in rs))
    if len(rates) > 1:
        say('Error per turn by rate (mean over directions):')
        for rate in rates:
            sel = [r for r in rs if r['rate'] == rate]
            line = f'  {rate:>4.1f} rad/s:'
            for k in ['gyro', 'odom', 'rv']:
                line += f'  {k} {np.mean([(r[k] - r["truth"]) * np.sign(r["truth"]) / (abs(r["truth"]) / 360) for r in sel]):+6.2f}'
            say(line)
    bc = [r['bias_change'] for r in rs if not math.isnan(r['bias_change'])]
    if bc:
        say(f'Gyro bias change across a trial (post - pre): mean {np.mean(bc) * 1e3:+.3f}, '
            f'max |{np.max(np.abs(bc)) * 1e3:.3f}| mrad/s')
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for k, mk in [('gyro', 'o'), ('odom', 's'), ('rv', '^')]:
        for r in rs:
            ax.scatter(r['rate'] * (1.02 if r['dirn'] > 0 else 0.98),
                       (r[k] - r['truth']) * np.sign(r['truth']) / (abs(r['truth']) / 360), marker=mk,
                       c=f'C{["gyro", "odom", "rv"].index(k)}',
                       facecolors='none' if r['dirn'] < 0 else None,
                       label=f'{k}' if r is rs[0] else None)
    ax.axhline(0, c='k', lw=0.5)
    ax.set_xlabel('spin rate (rad/s)   filled = CCW, open = CW')
    ax.set_ylabel('error per turn (deg, + = over-reads)')
    ax.legend()
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, 'spin_errors.png'), dpi=110)
    plt.close(fig)
    return res


# ---- 4. straights ---------------------------------------------------------------------
def rel(x0, y0, th0, x1, y1, th1):
    c, s = math.cos(th0), math.sin(th0)
    dx, dy = x1 - x0, y1 - y0
    return c * dx + s * dy, -s * dx + c * dy, th1 - th0


def straight_trial(tr, gscale, figdir, magcal=None):
    u, _ = imu_unique(tr['data']['imu'])
    od = dedupe(tr['data']['odom'])
    b, _ = gyro_bias(tr, u)
    yaw_o = np.unwrap(od['yaw'])
    # truth (tape frame -> start frame)
    t_al, t_lat, t_th = rel(tr['truth_x0'], tr['truth_y0'], tr['truth_th0'],
                            tr['truth_x1'], tr['truth_y1'], tr['truth_th1'])
    # wheel odometry
    o_al, o_lat, o_th = rel(od['x'][0], od['y'][0], yaw_o[0], od['x'][-1], od['y'][-1], yaw_o[-1])
    # wheel distance increments + gyro heading
    G = cumtrapz((u['gz'] - b) * gscale, u['stamp'])
    h = np.interp(od['stamp'], u['stamp'], G)
    dx, dy = np.diff(od['x']), np.diff(od['y'])
    ds = np.cos(yaw_o[:-1]) * dx + np.sin(yaw_o[:-1]) * dy   # signed wheel distance per step
    hm = 0.5 * (h[1:] + h[:-1])
    gx = np.r_[0, np.cumsum(ds * np.cos(hm))]
    gy = np.r_[0, np.cumsum(ds * np.sin(hm))]
    g_al, g_lat, g_th = gx[-1], gy[-1], h[-1] - h[0]
    dist = abs(t_al)
    r = dict(name=os.path.basename(tr['dir']), v=tr['v'], acc=tr['accel'], dec=tr['decel'],
             dirn=tr['direction'], dist=dist, t_al=t_al, t_lat=t_lat, t_th=math.degrees(t_th),
             o_al_err=o_al - t_al, o_lat_err=o_lat - t_lat, o_th_err=math.degrees(o_th - t_th),
             g_lat_err=g_lat - t_lat, g_th_err=math.degrees(g_th - t_th),
             dist_scale=t_al / o_al if abs(o_al) > 1e-6 else float('nan'))
    # braking: wheel accel vs IMU accel, pitch excursion
    c = tr['data']['cmd']
    off = np.median(u['t_rx'] - u['stamp'])
    v_w = np.gradient(np.r_[0, np.cumsum(ds)], od['stamp'])  # signed wheel speed from increments
    a_w = np.gradient(v_w, od['stamp'])
    ev = events(tr)
    pre = (u['t_rx'] >= ev.get('still_pre_start', 0) + 0.5) & (u['t_rx'] <= ev.get('move_start', 0))
    best = None
    for k in ['ax', 'ay', 'az']:
        a_i = np.interp(od['stamp'], u['stamp'], u[k] - (u[k][pre].mean() if pre.any() else 0))
        cc = np.corrcoef(a_w, a_i)[0, 1] if np.std(a_i) > 0 and np.std(a_w) > 0 else 0
        if best is None or abs(cc) > abs(best[1]):
            best = (k, cc)
    r['accel_axis'], r['accel_corr'] = best
    pitch_axis = max(['gx', 'gy'], key=lambda k: np.std(u[k]))
    pitch = np.degrees(cumtrapz(u[pitch_axis] - (u[pitch_axis][pre].mean() if pre.any() else 0), u['stamp']))
    r['pitch_pk'] = float(np.max(np.abs(pitch)))
    r['mag_dev'] = float('nan')
    if magcal is not None and has_mag(tr):
        m = dedupe(tr['data']['mag'])
        hm = magcal[1] * mag_heading(m, magcal[0])
        gm = np.interp(m['stamp'], u['stamp'], G)
        dv = np.degrees((hm - hm[0]) - (gm - gm[0]))
        r['mag_dev'] = float(np.max(np.abs(dv)))   # compass vs gyro heading along the path
        r['mag_dev_end'] = float(dv[-1])
    r['pitch_axis'] = pitch_axis
    # plot
    t0 = od['stamp'][0]
    fig, axs = plt.subplots(3, 1, figsize=(10, 8))
    if c is not None and len(c['t_rx']):
        axs[0].step(c['t_rx'] - off - t0, np.abs(c['v']), where='post', lw=0.8, label='|cmd v|')
    axs[0].plot(od['stamp'] - t0, np.abs(v_w), lw=0.8, label='|wheel v|')
    k = best[0]
    sgn = math.copysign(1, best[1]) * math.copysign(1, tr['direction'])
    axs[0].plot(u['stamp'] - t0, sgn * (u[k] - (u[k][pre].mean() if pre.any() else 0)) * 0.1, lw=0.6,
                alpha=0.7, label=f'imu {k} x0.1 (m/s^2, sign-matched)')
    axs[0].set_ylabel('m/s')
    axs[0].legend(fontsize=7)
    axs[1].plot(u['stamp'] - t0, pitch, lw=0.8, label=f'pitch from {pitch_axis} (deg)')
    axs[1].plot(od['stamp'] - t0, np.degrees(yaw_o - yaw_o[0]), lw=0.8, label='odom heading (deg)')
    axs[1].plot(od['stamp'] - t0, np.degrees(h - h[0]), lw=0.8, label='gyro heading (deg)')
    axs[1].legend(fontsize=7)
    axs[1].set_xlabel('s')
    ox = np.cos(-yaw_o[0]) * (od['x'] - od['x'][0]) - np.sin(-yaw_o[0]) * (od['y'] - od['y'][0])
    oy = np.sin(-yaw_o[0]) * (od['x'] - od['x'][0]) + np.cos(-yaw_o[0]) * (od['y'] - od['y'][0])
    axs[2].plot(ox, oy * 100, label='wheel odom')
    axs[2].plot(gx, gy * 100, label='wheel dist + gyro heading')
    axs[2].plot([t_al], [t_lat * 100], 'k*', ms=10, label='truth end')
    axs[2].set_xlabel('along (m)')
    axs[2].set_ylabel('lateral (cm)')
    axs[2].legend(fontsize=7)
    axs[0].set_title(f'{r["name"]}: along err {r["o_al_err"] * 100:+.1f} cm, lateral odom '
                     f'{r["o_lat_err"] * 100:+.1f} / gyro {r["g_lat_err"] * 100:+.1f} cm', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(figdir, f'{r["name"]}.png'), dpi=100)
    plt.close(fig)
    return r


def straight_analysis(trials, gscale, figdir, magcal=None):
    say()
    say('=' * 78)
    say(f'4. STRAIGHTS (tape)   gyro scale applied: {gscale:.5f}')
    say('=' * 78)
    rs = [straight_trial(tr, gscale, figdir, magcal) for tr in trials]
    say(f'{"trial":<34}{"dist":>6}{"al.err":>8}{"lat odom":>10}{"lat gyro":>10}{"th odom":>9}'
        f'{"th gyro":>9}{"pitch":>7}{"acc corr":>9}{"mag dev":>9}')
    say(f'{"":<34}{"m":>6}{"cm":>8}{"cm":>10}{"cm":>10}{"deg":>9}{"deg":>9}{"deg":>7}{"":>9}{"deg":>9}')
    for r in rs:
        say(f'{r["name"]:<34}{r["dist"]:>6.3f}{r["o_al_err"] * 100:>+8.2f}{r["o_lat_err"] * 100:>+10.2f}'
            f'{r["g_lat_err"] * 100:>+10.2f}{r["o_th_err"]:>+9.2f}{r["g_th_err"]:>+9.2f}'
            f'{r["pitch_pk"]:>7.2f}{r["accel_corr"]:>+9.2f}{r["mag_dev"]:>9.2f}')
    res = {'trials': rs}
    if rs:
        # per signed metre driven, so a scale error has the same sign forward and backward
        per_m = lambda key, scale=1.0: np.array([r[key] * scale / r['t_al'] for r in rs])
        al = per_m('o_al_err', 100)
        res['dist_err_cm_per_m'] = (float(al.mean()), float(al.std(ddof=1)) if len(rs) > 1 else float('nan'))
        res['dist_scale'] = float(np.mean([r['dist_scale'] for r in rs]))
        for k in ['o_th_err', 'g_th_err']:
            a = per_m(k)
            res[k + '_per_m'] = (float(a.mean()), float(a.std(ddof=1)) if len(rs) > 1 else float('nan'))
        for k in ['o_lat_err', 'g_lat_err']:
            a = per_m(k, 100)
            res[k + '_cm_per_m'] = (float(a.mean()), float(a.std(ddof=1)) if len(rs) > 1 else float('nan'))
        say(f'Distance error (+ = odom over-reads): {res["dist_err_cm_per_m"][0]:+.2f} +- {res["dist_err_cm_per_m"][1]:.2f} cm per m '
            f'(mean scale truth/odom {res["dist_scale"]:.5f})')
        say(f'Heading error per m, wheel odom: {res["o_th_err_per_m"][0]:+.3f} +- {res["o_th_err_per_m"][1]:.3f} deg; '
            f'gyro: {res["g_th_err_per_m"][0]:+.3f} +- {res["g_th_err_per_m"][1]:.3f} deg')
        say(f'Lateral error per m, wheel odom: {res["o_lat_err_cm_per_m"][0]:+.2f} +- {res["o_lat_err_cm_per_m"][1]:.2f} cm; '
            f'wheel dist + gyro heading: {res["g_lat_err_cm_per_m"][0]:+.2f} +- {res["g_lat_err_cm_per_m"][1]:.2f} cm')
        profiles = sorted(set((r['v'], r['acc'], r['dec']) for r in rs))
        if len(profiles) > 1:
            say('Along-track error by profile (slip shows up as a decel-dependent error):')
            for p in profiles:
                sel = [r for r in rs if (r['v'], r['acc'], r['dec']) == p]
                say(f'  v {p[0]:.1f} acc {p[1]:.1f} dec {p[2]:.1f}: along {np.mean([r["o_al_err"] for r in sel]) * 100:+.2f} cm'
                    f' (n={len(sel)}), pitch peak {np.mean([r["pitch_pk"] for r in sel]):.2f} deg')
        md = [r['mag_dev'] for r in rs if not math.isnan(r['mag_dev'])]
        if md:
            say(f'Compass vs gyro heading along the straights (max |dev| per trial): mean {np.mean(md):.2f}, '
                f'worst {np.max(md):.2f} deg. This is the floor/building distortion the compass would add.')
        say('Note: a 1 deg pitch puts 0.17 m/s^2 of gravity on the forward accel axis, so accel-based')
        say('slip checks are only trustworthy if the pitch peak is well under 1 deg.')
    return res


# ---- 5. filter numbers ----------------------------------------------------------------
def filter_numbers(st, sp, sr):
    say()
    say('=' * 78)
    say('5. NUMBERS FOR THE FUSION FILTER')
    say('=' * 78)
    if st:
        fs = st['fs']
        n = st['gz']['n1']
        say(f'Gyro z white noise: sigma {st["gz"]["std"]:.2e} rad/s per raw sample; '
            f'ARW {n:.2e} rad/sqrt(s) (= sigma per sample x sqrt(dt) at any sample rate)')
        say(f'  -> heading random walk from the gyro: {math.degrees(n) * math.sqrt(60):.3f} deg after 1 min, '
            f'{math.degrees(n) * math.sqrt(600):.3f} deg after 10 min')
        say(f'  -> Q_theta from gyro noise = ARW^2 = {n ** 2:.2e} rad^2/s')
        say(f'Gyro z bias instability {st["gz"]["bi"]:.2e} rad/s '
            f'(-> {math.degrees(st["gz"]["bi"]) * 600:.2f} deg over 10 min if not estimated)')
    if sp:
        g, o = sp['gyro'], sp['odom']
        say(f'Gyro scale: {g["scale"]:.5f} (CCW {g["scale_ccw"]:.5f}, CW {g["scale_cw"]:.5f}); '
            f'residual after scale {g["resid_turn_std"]:.2f} deg/turn')
        say(f'Wheel heading: systematic {o["err_turn_mean"]:+.2f} deg/turn (scale {o["scale"]:.5f}, fix in '
            f'DIFF_BASE_RADIUS), random after scale {o["resid_turn_std"]:.2f} deg/turn '
            f'(= {math.radians(o["resid_turn_std"]) / (2 * math.pi):.2e} rad per rad turned)')
        if not math.isnan(g['resid_turn_std']) and not math.isnan(o['resid_turn_std']) and g['resid_turn_std'] > 0:
            ratio = o['resid_turn_std'] / g['resid_turn_std']
            say(f'  -> after scale calibration of both, wheel/gyro random heading error ratio = {ratio:.2f} '
                f'(> 1: gyro better while turning)')
    if sr:
        say(f'Wheel distance: {sr["dist_err_cm_per_m"][0]:+.2f} +- {sr["dist_err_cm_per_m"][1]:.2f} cm/m')
        say(f'Wheel heading on straights: {sr["o_th_err_per_m"][1]:.3f} deg/m random, '
            f'gyro {sr["g_th_err_per_m"][1]:.3f} deg/m')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sessions', nargs='+')
    ap.add_argument('--out', default=None)
    ap.add_argument('--gyro-scale', type=float, default=None,
                    help='override the gyro scale used for the straights (default: from the spins, else 1)')
    args = ap.parse_args()
    trials = []
    for s in args.sessions:
        trials += load_session(os.path.expanduser(s))
    if not trials:
        raise SystemExit('no trials found (looked for trials.csv in each session folder)')
    out = args.out or (os.path.expanduser(args.sessions[0]) if len(args.sessions) == 1
                       else os.path.join(OUT_ROOT, f'analysis_{datetime.now():%Y%m%d_%H%M%S}'))
    figdir = os.path.join(out, 'plots')
    os.makedirs(figdir, exist_ok=True)
    say(f'IMU calibration analysis, {datetime.now():%Y-%m-%d %H:%M}')
    say('Sessions: ' + ', '.join(args.sessions))
    fig = rate_stats(trials)
    if fig:
        fig.savefig(os.path.join(figdir, 'rates.png'), dpi=110)
        plt.close(fig)
    st = sp = sr = None
    static = [t for t in trials if t['mode'] == 'static']
    if static:
        st = static_analysis(static[-1], figdir)
    spins = [t for t in trials if t['mode'] == 'spin']
    if spins:
        sp = spin_analysis(spins, figdir)
    straights = [t for t in trials if t['mode'] == 'straight']
    if straights:
        gs = args.gyro_scale if args.gyro_scale else (sp['gyro']['scale'] if sp else 1.0)
        sr = straight_analysis(straights, gs, figdir, sp.get('mag_cal') if sp else None)
    filter_numbers(st, sp, sr)
    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write('\n'.join(LOG) + '\n')
    print(f'\nWrote {out}/summary.txt and {figdir}/')


if __name__ == '__main__':
    main()
