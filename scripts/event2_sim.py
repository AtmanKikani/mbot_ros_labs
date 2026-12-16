#!/usr/bin/env python3
"""Event 2 from start to finish in the simulator: map (Level 1), restart everything, unknown start, patrol (Level 3).
Runs on the PC, in mbot_sim's environment; it only uses mbot_sim, it changes nothing there.

    cd ~/mbot_home/mbot_sim && source env.sh
    flock /tmp/mbot_sim.lock python ~/mbot_home/mbot_ros_labs/src/scripts/event2_sim.py maze:20-25 --maze wall_tags -j 3
    ... --only map        Level 1 only            ... --only patrol --runs FOLDER     Level 3 again on maps made earlier
Every run is real time (up to 10 min). Seeds 900-939 are held out: final check only (--final).
"""
import argparse, csv, json, math, os, signal, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
from queue import Queue
import numpy as np
SIM = Path(os.environ["MBOT_SIM"]); sys.path[:0] = [str(SIM), str(SIM / "tools")]
from mbot_sim import mazes  # noqa: E402
from run_scenarios import command, spans  # noqa: E402

TAGS = "{home}/mbot_ros_labs/src/mbot_nav/config/tags_event2.yaml"


def nodes(phase, run_dir, extra):
    slam = "slam" if phase == "map" else "localize"
    return [("rectify", "image_proc/rectify_node --ros-args -r image:=/camera/image_raw -r camera_info:=/camera/camera_info"),
            ("apriltag", f"apriltag_ros/apriltag_node --ros-args -r image_rect:=/image_rect -r camera_info:=/camera/camera_info --params-file {TAGS}"),
            ("slam", f"mbot_slam/slam_node --ros-args -p mode:={slam} -p run_dir:={run_dir}"),
            ("nav", "mbot_nav/navigation_node --ros-args -p pose_source:=tf"),
            ("control", "mbot_nav/controller_node --ros-args -p use_localization:=true -p controller:=pure_pursuit -p mode:=precise"),
            ("mission", f"mbot_nav/event2_mission --ros-args -p mode:={phase} -p run_dir:={run_dir} {extra}")]


def phase(name, world, seed, a, out, dom, start=None):
    """One phase with fresh nodes. Ends when the mission says it is done, or at the time limit."""
    out.mkdir(parents=True, exist_ok=True); limit = a.map_limit if name == "map" else a.patrol_limit
    env = {**os.environ, "ROS_DOMAIN_ID": str(dom), "OMP_NUM_THREADS": "1", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}; procs = []; run_dir = out.parent / "run"; run_dir.mkdir(exist_ok=True)
    def go(cmd, log): procs.append(subprocess.Popen(cmd, env=env, cwd=SIM, stdout=open(out / f"{log}.log", "w"), stderr=subprocess.STDOUT, start_new_session=True))
    try:
        go([sys.executable, "-m", "mbot_sim.ros_node", "--world", world, "--seed", str(seed), "--level", str(a.level), "--duration", str(limit), "--camera", "--out", str(out / "score.json"), "--save-map", str(out / "map.npz"),
            *(["--start", *map(str, start)] if start else []), *(["--maze", *a.maze] if a.maze else [])], "sim")
        t0 = time.time()
        while "mbot_sim]: world" not in (out / "sim.log").read_text():
            if procs[0].poll() is not None or time.time() - t0 > 90: raise RuntimeError("simulator did not start, see sim.log")
            time.sleep(.1)
        time.sleep(1.5)
        for log, cmd in nodes(name, run_dir, a.mission):       # the detector takes 4.5 GB without this library (see fewer_bits.c)
            go((["env", f"LD_PRELOAD={SIM}/ws/install/mbot_nav/lib/mbot_nav/libfewer_bits.so"] if log == "apriltag" else []) + command(cmd), log)
        t0 = time.time()
        while procs[0].poll() is None and procs[-1].poll() is None and time.time() - t0 < limit + 30 and "SUMMARY " not in (out / "mission.log").read_text(): time.sleep(.5)
        wall = time.time() - t0; dead = [p.args[0].split("/")[-1] for p in procs[1:] if p.poll() not in (None, 0)]; time.sleep(1.5)
        if procs[0].poll() is None: os.killpg(procs[0].pid, signal.SIGINT)
        procs[0].wait(20); s = json.loads((out / "score.json").read_text()); late = (out / "sim.log").read_text().count("behind real time")      # score.json says 0 when the simulator is stopped by a signal
        return {**s, "late": late, "crashed": dead, "wall_s": round(wall, 1), "finished": any("SUMMARY " in l and "INCOMPLETE" not in l for l in (out / "mission.log").read_text().splitlines()), "summary": next((l.split("SUMMARY ")[1] for l in (out / "mission.log").read_text().splitlines() if "SUMMARY " in l), "none")}
    except Exception as e: return dict(error=f"{type(e).__name__}: {e}")
    finally:
        for p in procs:
            if p.poll() is None: os.killpg(p.pid, signal.SIGINT)
        t = time.time() + 4
        for p in procs:
            try: p.wait(max(.1, t - time.time()))
            except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL); p.wait()


def unknown_start(world, words, seed):
    """Somewhere in the maze, any heading, at most 10 cm from a cell's middle; not the start cell, not on a standing tag."""
    spec = mazes.from_name(world, words) if mazes.is_maze(world) else None; r = np.random.default_rng(7000 + seed)
    if spec is None: raise SystemExit("unknown starts need a maze: world")
    home = tuple(int(math.floor(v)) for v in spec["start"][:2]); busy = {tuple(int(math.floor(v)) for v in t["pose"][:2]) for t in spec["tags"] if "stand" in t}
    C = sorted(c for c in {tuple(c) for c in mazes.cells_of(spec)} if c != home and c not in busy); c = C[int(r.integers(len(C)))]
    return round(c[0] + .5 + float(r.uniform(-.16, .16)), 3), round(c[1] + .5 + float(r.uniform(-.16, .16)), 3), round(float(r.uniform(-180, 180)), 1)


def line(n, r):
    if "error" in r: return f"{n}: {r['error']}"
    e = r["end_error"]; m = r["map"]; hits = " ".join(f"{k}@{v['first_s']}s" for k, v in r["hits"].items()) or "none"
    return (f"{n}: {'complete' if r['finished'] else 'INCOMPLETE'} in {r['wall_s']:.0f} s, end {math.hypot(e['x_cm'], e['y_cm']):.1f} cm {e['deg']:+.1f} deg, tags {r.get('tags_visited')} of {r.get('tags_wanted')}, hits {hits}, "
            f"map {m and (m['verdict'], m['precision'], m['recall'])}, {r['distance_m']} m" + (f", CRASHED {r['crashed']}" if r["crashed"] else "") + (f", INVALID: the simulator fell behind real time {r['late']} times, PC overloaded" if r["late"] else "") + (f", STALLED {r['worst_stall_ms']} ms" if r["worst_stall_ms"] > 150 else ""))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); A = p.add_argument
    A("worlds", nargs="+"); A("--maze", nargs="*", default=[]); A("--level", type=float, default=1.0); A("-j", type=int, default=3); A("--only", choices=["map", "patrol"]); A("--runs", help="folder of an earlier batch, for --only patrol")
    A("--map-limit", type=float, default=480); A("--patrol-limit", type=float, default=360); A("--mission", default="", help="extra parameters for event2_mission, e.g. '-p expected_tags:=4'"); A("--final", action="store_true"); A("--name", default="event2_full")
    a = p.parse_args(); W = list(spans(a.worlds)); a.maze = list(a.maze)
    if not a.final and any(900 <= int(w.split(":")[-1]) <= 939 for w in W if mazes.is_maze(w)): sys.exit("seeds 900-939 are held out (use --final only for the final check)")
    root = Path(a.runs).resolve() if a.runs else SIM.parent / "event2_lab/full" / f"{datetime.now():%Y%m%d_%H%M%S}_{a.name}"; doms = Queue(); [doms.put(80 + i) for i in range(a.j)]; rows = []
    def job(w):
        d = doms.get(); seed = int(w.split(":")[-1]); o = root / w.replace(":", "_"); R = {}
        try:
            if a.only != "patrol": R["map"] = phase("map", w, seed, a, o / "map", d); print(line(f"{w} map   ", R["map"]), flush=True)
            if a.only != "map":
                if not (o / "run/points.bin").exists(): R["patrol"] = dict(error="no saved map"); print(f"{w} patrol: no saved map", flush=True)
                else: st = unknown_start(w, a.maze, seed); R["patrol"] = phase("patrol", w, seed, a, o / "patrol", d, st); print(line(f"{w} patrol from {st}", R["patrol"]), flush=True)
        finally: doms.put(d)
        rows.append((w, R)); return R
    with ThreadPoolExecutor(a.j) as ex: list(ex.map(job, W))
    (root / "all.json").write_text(json.dumps(dict(rows), indent=1))
    for ph in ("map", "patrol"):
        X = [r[ph] for _, r in rows if ph in r]; G = [x for x in X if "error" not in x and not x["late"]]
        if not G: continue
        E = np.array([math.hypot(x["end_error"]["x_cm"], x["end_error"]["y_cm"]) for x in G]); T = np.array([x["wall_s"] for x in G]); ok = [x["finished"] and not x["hits"] and (ph == "map" or x.get("tags_visited") == x.get("tags_wanted")) and e < 3 and abs(x["end_error"]["deg"]) < 15 for x, e in zip(G, E)]
        print(f"\n{ph}: {len(G)}/{len(X)} valid runs, {sum(x['finished'] for x in G)} complete by the mission's own count, {sum(not x['hits'] for x in G)} without contact, {int((E < 3).sum())} within 3 cm, everything right {sum(ok)} | time median {np.median(T):.0f} s, max {T.max():.0f} | end median {np.median(E):.1f} cm, worst {E.max():.1f}"
              + (f" | all tags in order {sum(x.get('tags_visited') == x.get('tags_wanted') for x in G)}/{len(G)}" if ph == "patrol" else f" | map precision {np.mean([x['map']['precision'] for x in G if x['map']]):.3f} recall {np.mean([x['map']['recall'] for x in G if x['map']]):.3f}"))
    print(root)


if __name__ == "__main__": main()
