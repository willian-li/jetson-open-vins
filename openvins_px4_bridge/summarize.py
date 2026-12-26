"""Build reports/live.json from one stopped bench run."""
from pathlib import Path
import sys,json,math

rows=[]
with Path(sys.argv[1]).open(errors='replace') as f:
    for line in f:
        if line.startswith("REPORT "):
            rows.append(json.loads(line[7:]))
active=[r for r in rows if r['rx']]
if not active:
    raise RuntimeError("No preview received")
last=rows[-1]
unique={}
for row in active:
    unique.setdefault(row['rx'],row)
base=active[0]
series=list(unique.values())
end=next((r for r in reversed(series) if not r.get('events')),base)
duration=end['now']-base['now']
report=dict(source=sys.argv[1],last=last,
    receiver_hz=(end['rx']-base['rx'])/duration if duration else None,
    sample_period_s=1,
    largest_displacement_m=max(math.dist(r['pos'],base['pos']) for r in series),
    rotation_deg=max(math.degrees(2*math.acos(min(1,abs(sum(x*y for x,y in zip(r['quat'],base['quat'])))))) for r in series),
    fmu_seen=any(r['fmu'] for r in rows),
    quality_range=[min(r['quality'] for r in series),max(r['quality'] for r in series)],
    timeline=[{k:r.get(k) for k in ('now','rx','l','r','pos','quat','quality','age_us','points','resets')} for r in active])
Path('reports/live.json').write_text(json.dumps(report,indent=2))
print({k:v for k,v in report.items() if k!='timeline'})
