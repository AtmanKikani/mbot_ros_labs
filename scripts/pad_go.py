#!/usr/bin/env python3
"""Prints "go" once any gamepad button is pressed, to start event2_run.sh from the gamepad: pad_go.py | event2_run.sh map NAME"""
import glob, os, struct, sys, time
say = lambda x: print(x, file=sys.stderr, flush=True)
fd = None; say(">>> Switch the gamepad on, then press ANY button to start." if not glob.glob("/dev/input/js*") else ">>> Press ANY button on the gamepad to start.")
while True:
    if fd is None:
        dev = os.environ.get("PAD_DEV") or next(iter(sorted(glob.glob("/dev/input/js*"))), "")
        try: fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK); time.sleep(.5); say("    gamepad connected, waiting for a button")
        except OSError: fd = None; time.sleep(.3); continue
    try: e = os.read(fd, 8)
    except BlockingIOError: time.sleep(.01); continue
    except OSError: e = b""
    if len(e) < 8: os.close(fd); fd = None; time.sleep(.3); continue
    if e[6] == 1 and struct.unpack("h", e[4:6])[0]: break
say(">>> GO. Hands off. Once it moves, ANY button STOPS the robot.")
try:
    for _ in range(40): print("go", flush=True); time.sleep(1)       # the run script ignores what comes before it is ready
except BrokenPipeError: os._exit(0)
