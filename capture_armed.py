"""Arm the bot, let it run away/fall, then dump the flight recorder.

    python capture_armed.py

The robot must be standing on the floor, upright, clear space in front.
"""
import serial, time, sys

PORT, BAUD = 'COM15', 115200
RUN_SECONDS = 8.0

def drain(s, sec):
    b, t = b'', time.time()
    while time.time() - t < sec:
        d = s.read(8192)
        if d:
            b += d
    return b

s = serial.Serial(PORT, BAUD, timeout=0.2)
time.sleep(0.3)
drain(s, 1.0)

print("arm ->", end=" ", flush=True)
s.write(b'a\n'); s.flush()
print(drain(s, 0.8).decode('utf-8', 'replace').strip().splitlines()[-1:])

print(f"running {RUN_SECONDS:.0f} s ...", flush=True)
live = drain(s, RUN_SECONDS)

print("disarm ->", end=" ", flush=True)
s.write(b'x\n') if False else None
s.write(b'a\n'); s.flush()          # toggle: disarm
time.sleep(1.0)
drain(s, 1.5)

s.write(b'v\n'); s.flush(); drain(s, 0.5)   # stream off
s.write(b'l\n'); s.flush()                  # dump recorder

buf, t = b'', time.time()
while time.time() - t < 40:
    d = s.read(65536)
    if d:
        buf += d
        t = time.time()
        if b'# --- log end ---' in buf:
            break
s.close()

open('armed_dump.txt', 'wb').write(buf)
print(f"\ndump {len(buf)} bytes, complete={b'# --- log end ---' in buf}")
