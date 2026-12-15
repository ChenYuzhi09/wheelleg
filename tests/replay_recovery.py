"""Feed the Dec 13 obstacle session to recovery_guard.c at 500 Hz, holding each sample."""
import csv
import math
import sys

with open(sys.argv[1], encoding="utf-8-sig") as file:
    tick = None
    for row in csv.DictReader(file):
        if not "2026-12-13T03:08:48" <= row["time"] < "2026-12-13T03:12:24":
            continue
        now = int(row["Wheel_Motor[0].Data.LastFeedbackMs [u32]"])
        if tick is None:
            tick = now
        while tick < now:
            print(tilt, lateral)
            tick += 2
        x, y, z = (float(row[f"INS_Info.Gravity[{i}] [f32]"]) for i in range(3))
        norm = math.hypot(x, y, z)
        tilt, lateral = math.degrees(math.acos(-z / norm)), y / norm
