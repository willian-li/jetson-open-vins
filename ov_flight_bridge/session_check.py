"""Compare PX4 uorb status snapshots across ground tests."""
import sys
from pathlib import Path
topics = ['vehicle_attitude','vehicle_odometry','vehicle_status','vehicle_local_position']
def snapshot(path):
    lines = [s.split() for s in Path(path).read_text().splitlines()]
    return {t: next(int(s[2]) for s in lines if s[:2]==[t,'0']) for t in topics}
rows = [snapshot(p) for p in sys.argv[1:]]
for row in rows:
    print(row)
if len(rows)<3 or any(all(b[t]>a[t] for t in topics) for a,b in zip(rows,rows[1:])):
    sys.exit("Insufficient samples or joint subscription growth")
print("PASS: no joint growth")
