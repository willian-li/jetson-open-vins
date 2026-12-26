"""Check live bench logs; no ROS or vehicle connection."""
import sys
from pathlib import Path

def check(folder):
    path = Path(folder) / 'bridge.log'
    if not path.is_file():
        return 'NOT STARTED'
    lines = path.read_text().splitlines()
    def records(prefix):
        return [dict(p.split('=', 1) for p in line.split() if '=' in p)
                for line in lines if line.startswith(prefix)]
    calls, rows = records('publish='), records('mono=')
    if not calls or not rows:
        return 'NO OUTPUT'
    first = float(calls[0]['call_ms'])
    good = next((i for i,r in enumerate(rows) if r['ev']=='111' and int(r['sent'])>0),len(rows))
    stable = rows[good:]
    def unsafe(r):
        waiting = r['arm']=='0' and r['sent']=='0' and r['state']=='init'
        return r['locked']!='0' or (r['arm']!='1' and not waiting)
    worst = max(float(c['call_ms']) for c in calls)
    if worst >= 40 or any(unsafe(r) for r in rows):
        return f'FAIL first_ms={first} worst_ms={worst} last={rows[-1]["state"]}'
    if not stable:
        return 'NO FUSION'
    a,b = stable[0],stable[-1]
    dt = float(b['mono'])-float(a['mono'])
    if dt < 15:
        return f'SHORT {dt:.2f}s'
    hz = (int(b['sent'])-int(a['sent']))/dt
    gap = max(float(r['peak_gap']) for r in stable)
    ok = 28 <= hz <= 32 and gap < .16 and all(
        r['state']=='valid' and r['ev']=='111' and r['resets']==a['resets'] for r in stable)
    return f'{"PASS" if ok else "FAIL"} first_ms={first} duration={dt:.1f}s rate={hz:.2f} gap_ms={gap*1000:.2f}'

failed = not sys.argv[1:]
for folder in sys.argv[1:]:
    result = check(folder)
    print(folder, result)
    failed |= not result.startswith('PASS')
sys.exit(int(failed))
