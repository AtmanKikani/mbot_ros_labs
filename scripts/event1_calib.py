#!/usr/bin/env python3
"""Turns the newest robot_characterise.py run into ~/mbot_ros_labs/Competition/event1_calib.json for the racing line.
Only ever lowers the wheel top speeds: the firmware limits the wheels to the stored values anyway."""
import glob, json, os, sys
STORED = dict(L=0.652, R=0.619)                              # m/s at 9.45 V under load, measured driving straight
run = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.expanduser("~/mbot_characterisation/*/summary.json")), key=os.path.getmtime)
s = json.load(open(run if run.endswith(".json") else os.path.join(run, "summary.json"))); out = os.path.expanduser("~/mbot_ros_labs/Competition/event1_calib.json")
if "still" in s: print(f"gyro: drift {s['still']['bias_mrad_s']:+.2f} mrad/s, heading moved {s['still']['odom_hold_deg']:.3f} deg while still" + ("  <<< should be under 0.05: let it stand 20 s and repeat" if abs(s['still']['odom_hold_deg']) > .05 else "  (good)"))
t = s.get("topspeed", {})
if len(t) < 4: print("no complete speed measurement: the stored values stay in use"); sys.exit(1)
ratio = {w: min(t[f"{w}_{d}"]["w_top"] * s["current"]["DIFF_WHEEL_RADIUS"] * 8.45 / (t[f"{w}_{d}"]["v_loaded"] - 1.0) for d in ("POS", "NEG")) / STORED[w] for w in "LR"}
for w in "LR": print(f"{'left' if w == 'L' else 'right'} wheel: {100 * ratio[w]:.0f}% of the stored top speed")
if min(ratio.values()) < .88 or max(ratio.values()) > 1.12:
    if os.path.exists(out): os.remove(out)
    print("OUTSIDE 88-112%: not used. Check wheels, battery and that nothing rubs. Use 'comp.sh speed', not 'race'."); sys.exit(1)
c = {f"top_{n}": round(STORED[w] * min(1.0, ratio[w] + .02), 4) for w, n in (("L", "left"), ("R", "right"))}      # 2%: turning on the spot loads the wheels a little more
json.dump({**c, "ratio": ratio, "run": run}, open(out, "w"), indent=1); print(f"CALIBRATION OK: racing line uses {c['top_left']:.3f} / {c['top_right']:.3f} m/s (stored {STORED['L']} / {STORED['R']})")
