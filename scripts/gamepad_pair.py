#!/usr/bin/env python3
"""Find a Bluetooth gamepad that is in pairing mode and pair it. Run it, then try button combinations on the pad.

    python3 ~/mbot_ros_labs/src/scripts/gamepad_pair.py
Only devices that look like a gamepad are offered, and nothing is paired without your "y".
"""
import glob, re, subprocess, sys, threading, time
P = subprocess.Popen(["bluetoothctl", "--agent", "NoInputNoOutput"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
out = []
def reader():
    for l in P.stdout: out.append(re.sub(r"\x1b\[[0-9;?]*[a-zA-Z]|[\r\x01\x02]", "", l).strip())
threading.Thread(target=reader, daemon=True).start(); sys.stdout.reconfigure(line_buffering=True)
def cmd(c, want="", wait=0.):                        # send a line, return what was printed until `want` (a pattern) or the time limit
    k = len(out); P.stdin.write(c + "\n"); P.stdin.flush(); t = time.time()
    while time.time() - t < wait and not (want and re.search(want, "\n".join(out[k:]))): time.sleep(.1)
    return "\n".join(out[k:])
def info(mac): return subprocess.run(["bluetoothctl", "info", mac], capture_output=True, text=True, timeout=10).stdout
PAD = re.compile(r"game ?pad|controller|joy-?con|joystick|playstation|dualshock|x-?box|shanwan|gamesir|ipega|8bitdo", re.I)
def pad(i):                                          # icon, device class 0x05xx with joystick/gamepad bits, or a telling name
    c = re.search(r"Class: 0x([0-9a-f]+)", i); c = int(c[1], 16) if c else 0; n = re.search(r"Name: (.*)", i)
    return "input-gaming" in i or ((c >> 8) & 31 == 5 and (c >> 2) & 15 in (1, 2)) or bool(n and PAD.search(n[1]))

seen, asked, t0, shown = {}, set(), time.time(), 0
try:
    time.sleep(1); cmd("power on", wait=1); cmd("default-agent", wait=.5); cmd("pairable on", wait=.5); cmd("scan on", "Discovery started|Failed", 5)
    print("Searching. Put the pad in pairing mode now (LEDs usually flash fast). Ctrl+C ends.\n")
    while time.time() - t0 < 900:
        for l in out[:]:
            m = re.search(r"Device ((?:[0-9A-F]{2}:){5}[0-9A-F]{2})", l)
            if m: seen.setdefault(m[1], 0)
        del out[:-400]
        for mac, last in list(seen.items()):
            if mac in asked or time.time() - last < 4: continue
            seen[mac] = time.time(); i = info(mac)
            if not pad(i) or "Paired: yes" in i and "Connected: yes" in i: continue
            asked.add(mac); name = re.search(r"Name: (.*)", i); name = name[1] if name else "(no name)"
            if input(f"\nFound: {name}  {mac}\nIs this your pad? Pair it? [y/n] ").strip().lower() != "y": continue
            r = cmd(f"pair {mac}", r"Pairing successful|Failed to pair|AlreadyExists|not available", 30); print("  pairing:", "ok" if re.search("successful|AlreadyExists", r) else r[-200:])
            cmd(f"trust {mac}", "trust succeeded|Failed", 5); r = cmd(f"connect {mac}", r"Connection successful|Failed to connect", 20); time.sleep(3)
            i = info(mac); js = glob.glob("/dev/input/js*")
            if "Connected: yes" in i and js:
                print(f"\nDONE: {name} is connected ({js[0]}). Next time just press the PS button.\nNow test it:  python3 ~/mbot_ros_labs/src/scripts/gamepad_drive.py --test"); sys.exit()
            print(f"  not working yet (connected: {'yes' if 'Connected: yes' in i else 'no'}, joystick: {js or 'none'}). Put it in pairing mode again, or try the next combination."); cmd(f"remove {mac}", "removed|not available", 5); asked.discard(mac); seen.pop(mac, None); cmd("scan on", "Discovery started|Failed", 3)
        if time.time() - shown > 5: shown = time.time(); print(f"\r  {int(shown - t0)} s, {len(seen)} Bluetooth devices around, no gamepad yet ", end="", flush=True)
        time.sleep(.5)
except KeyboardInterrupt: print("\nStopped.")
finally:
    try: cmd("scan off", wait=1); cmd("quit", wait=.5)
    except Exception: pass
    P.terminate()
