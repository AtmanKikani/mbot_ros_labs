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

## 5. Test state (2026-12-16)
The forklift must be **off** for Events 1 and 2: the safety distances assume it.

| Part | On the robot | In the simulator (sim-v2) |
|---|---|---|
| Event 2 mapping + Level 3 | Complete in run_3: 4 of 4 tags, both ends within 0.4 cm | 6 of 6 mazes, no contact |
| Two small Event 2 changes after run_3 (looser final heading, camera check on arrival) | no | no |
| `accuracy` with SLAM | **never** | 6 of 6: 44-52 s, at most 2.1 cm off, map Excellent |
| `speed` | same controller and path drove 15.4 s; this command never | 3 of 3: 15 s |
| `race` | same line and settings drove 9.99 s; this command never | 6 of 6 finished in about 10 s, **1 of 6 brushed a cone** |
| `calib` | **never** | no |
| Stop button, Events 1 and calibration | only with a stand-in robot | - |

So do one `accuracy` run and one `speed` run on the practice track before they count.
