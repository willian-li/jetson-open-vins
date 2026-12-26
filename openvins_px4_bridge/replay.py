import csv,sys,json
from pathlib import Path
from gate import Gate

def run(path):
    gate=Gate()
    low=[]
    with path.open() as f:
        for k,*v in csv.reader(f):
            event=(k,*map(float,v))
            if k in 'lr' and event[3]<1.8:
                low.append(event[2])
            gate.update(event)
    return dict(**gate.summary(),low_window=[min(low),max(low)] if low else None,
                previews_in_low=sum(min(low)<=s<=max(low) for s in gate.sent) if low else None)

if __name__=='__main__':
    root=Path(sys.argv[1])
    files=sorted(root.glob('*/data.csv')) or sorted(root.glob('*.csv'))
    assert len(files)>=6
    data={str(p.relative_to(root)):run(p) for p in files}
    Path('reports').mkdir(exist_ok=True)
    Path('reports/replay.json').write_text(json.dumps(data,indent=2))
    for path,r in data.items():
        print(path,r['counts'],r['events'],r['previews_in_low'])
