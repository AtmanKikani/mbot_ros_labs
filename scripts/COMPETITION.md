# Competition day (team 5 AM): Events 1 and 2

Everything is one command. In every terminal, first:
```bash
cd ~/mbot_ros_labs/src/scripts
```
**Start:** press any gamepad button **once**, then hands off. **Stop:** once it has moved for 1 s, any button.
**If the gamepad fails:** lift the robot, or `./comp.sh stop` in a second terminal. Stay within reach.

## 1. Set up (5 min)
1. Full battery (about 11 V). Wheels clean, nothing loose, camera lens clean.
2. Switch the robot on, wait 1 min, switch the gamepad on and wait for a steady light.
3. `./comp.sh check` and fix every line that says FIX, until it says **READY**. Repeat after each battery swap.
4. Optional, after each gamepad connection: `sudo hcitool lst 98:B6:2F:AE:C1:38 3200`. The robot then notices a lost gamepad after 2 s instead of 20.

## 2. Event 1 (300 points)
| Step | Command | Time | Worth |
|---|---|---|---|
| Calibration, once | `./comp.sh calib` | 1 min | nothing by itself, it's a health check |
| Accuracy run **with SLAM** | `./comp.sh accuracy` | 1 min | 100 pose + 100 map |
| Speed run, announced path | `./comp.sh speed` | 15 s | 100 (50 s or less) |
| Speed run, racing line | `./comp.sh race` | 10 s | 100, only faster |

1. **Calibration:** clear 1 m around the robot. It stands still for 15 s, then **spins fast** both ways. If it says FAILED or OUTSIDE, skip it. **Don't flash anything today.**
2. **Place the robot** on Start, facing along the first leg (the 2 ft one). Aim carefully: 1.5 deg off can already cost a cone on the racing line. Let it stand still.
3. **Accuracy first.** The rules want SLAM running and a map. It corrects its end pose by itself, so don't touch it until `SUMMARY`. Show the judge the picture: `./comp.sh map` prints where it is.
4. **Then `speed`.** It follows the announced path and banks the 100 points.
5. **`race` only if the instructor allows cutting inside the path.** Ask first. It touched a cone in 1 of 6 simulated runs, and it earns no more points than `speed`: only the bonus for the fastest time.

## 3. Event 2 (500 points, 10 minutes)
`./comp.sh event2` does mapping and Level 3. Level 3 also earns the Level 2 points.

1. Robot on the start mark, press once. It explores, finds the 4 tags and comes back (2-5.5 min).
2. Wait for `Now put the robot anywhere in the maze`. **Tell the instructor that mapping is done: Level 1 is scored now.** Nobody touches the robot before that.
3. The instructor places the robot. Press once. It finds itself, visits the tags in ID order with a full turn at each, and returns (2-4 min).
4. Map picture for the judge: `./comp.sh map` in a second terminal.

**Battery:** below 9.5 V start nothing.

## 4. If something goes wrong
| What you see | Do this |
|---|---|
| Robot doesn't move 30 s after the press | Read the last lines. Don't press again. `./comp.sh stop`, `./comp.sh check`, start again |
| `no /scan` or `OPERATION_TIMEOUT` | Replug the lidar's USB, start again |
| No data from the board | Press its reset button, wait 10 s, `check` |
| Level 3 was stopped or went wrong | `./comp.sh level3` uses the newest map again, no new mapping |
| "still ambiguous", doesn't drive | It turns by itself. Gives up after 90 s: `./comp.sh level3` from another spot |
| Mapping found fewer than 4 tags | Go on anyway: Level 3 visits the known ones, then searches |
| Mapping went wrong | `./comp.sh stop`, robot on the start mark, `./comp.sh event2` |
| `Raceline refused` | Robot moved after the reset. Put it on Start, run it again |
| "Something is still running" | `./comp.sh stop` |

Each event can be run several times and the best run counts. So bank a safe run first.

## 5. Results on the competition day (2026-12-16)
The forklift must be **off** for Events 1 and 2: the safety distances assume it.

| Part | On the robot |
|---|---|
| Event 2 mapping | `comp2` 151 s, `comp3` 161 s: 4 of 4 tags, ends 0.2 and 0.6 cm off by SLAM. `comp3` with the clean map (full points) |
| Event 2 Level 3 | `comp2`: 139 s, 4 of 4 tags in order, end 0.4 cm off |
| `accuracy` with SLAM | 45.3 and 45.2 s, ends 0.2 and 0.3 cm off |
| Racing line, 5 cm gap (what `race` drives) | 9.2 s at 11.4 V, **bumped 2 cones** |
| Racing line, 6.5 cm gap (`old_10cm_cones/event1_5cm.csv`) | 9.4 s, cones not reported |
| Racing line, 9.5 cm gap (`old_10cm_cones/event1_8cm.csv`) | 9.9 s, clean |
| `event1_full_gap65_end8.csv`, `event1_full_gap55_end8.csv` | no run recorded. Simulated 9.4 and 9.3 s |
| `calib`, and `speed` as a command | never |

**Without a gamepad:** `./event2_run.sh map|patrol|accuracy <name>`, then type `go`. Only Ctrl+C stops the robot then.
**A racing line without lidar or gamepad** (Enter starts it): `ros2 launch mbot_nav event1.launch.py mode:=race run_dir:=<folder> line:=<csv>`
**Live map for the judge:** `python3 live_map.py`, then open `http://<robot address>:8080`.
