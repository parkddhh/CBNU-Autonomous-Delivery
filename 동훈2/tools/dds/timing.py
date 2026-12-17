"""Compare display event counts and message timing over a completed run."""
import csv, sys, statistics as st
from bisect import bisect_left
from collections import Counter
from pathlib import Path

root=Path('validation/dds')
ticks=list(map(int,(root/'display.ns').read_text().splitlines()))
for path in sys.argv[1:]:
    rows=list(csv.DictReader((root/path/'data/frames.csv').open()))
    mono=[int(r['mono']) for r in rows]
    t0,t1=mono[0],mono[-1]
    source=[int(r['source']) for r in rows]
    seq=[int(r['seq']) for r in rows]
    assert ticks[0]<=t0<t1<=ticks[-1]
    print(path,'display events/sec', (bisect_left(ticks,t1)-bisect_left(ticks,t0))*1e9/(t1-t0))
    counts=Counter()
    for i in range(1,len(rows)):
        if seq[i]==seq[i-1]+1:
            counts[bisect_left(ticks,mono[i])-bisect_left(ticks,mono[i-1])]+=1
    print('display events per consecutive interval',counts)
    fps=[];hz=[]
    for a in range(t0,t1-5*10**9,5*10**9):
        b=a+5*10**9
        i,j=bisect_left(mono,a),bisect_left(mono,b)
        fps.append((bisect_left(ticks,b)-bisect_left(ticks,a))/5)
        hz.append((seq[j]-seq[i])*1e9/(source[j]-source[i]))
    print('5s windows',len(fps),'display min/max',min(fps),max(fps),'writer min/max',min(hz),max(hz))
    if len(set(fps))>1 and len(set(hz))>1:
        print('r',st.correlation(fps,hz))
    events={}
    positions=set()
    for row in csv.reader((root/'monitor.csv').open()):
        if t0<=int(row[0])<=t1:
            if row[1]=='ego':
                positions.add(tuple(row[2:]))
            events.setdefault(row[1],[]).append(int(row[0]))
    print('positions',len(positions))
    for name,t in events.items():
        gaps=[(b-a)/1e6 for a,b in zip(t,t[1:])]
        if gaps:
            print(name,len(t),'Hz',1000/st.mean(gaps),'max ms',max(gaps),'coverage',(t[-1]-t[0])/(t1-t0))
