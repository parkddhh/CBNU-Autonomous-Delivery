import csv, statistics as st, sys
from pathlib import Path
from bisect import bisect_left
from collections import Counter

root = Path('validation/dds')
display = list(map(int,(root/'display.ns').read_text().splitlines()))
def errors(path):
    a,b = [l.split() for l in path.read_text().splitlines() if l.startswith('Udp:')]
    return int(b[a.index('RcvbufErrors')])
def average(rows,k):
    return st.mean(float(x[k]) for x in rows)
print('mode seconds tx rx loss% max_ms burst dds_ms udp_err CPU RAM_GiB GPU VRAM FPS_proxy r')
for path in sorted(root.glob('*/report'),key=lambda p:p.stat().st_mtime):
    p = path.parent
    f,r = [list(csv.DictReader((p/'data'/name).open())) for name in ('frames.csv','resources.csv')]
    def values(key):
        return [int(row[key]) for row in f]
    def delta(a):
        return [y-x for x,y in zip(a,a[1:])]
    t,s,q = map(values,('mono','source','seq'))
    duration = (t[-1]-t[0])/1e9
    n = q[-1]-q[0]
    assert len({row['gid'] for row in f})==1 and min(delta(q))>0
    assert set(values('bytes'))=={1112064} and set(values('points'))=={69504}
    fps,tx = [],[]
    for a in range(t[0],t[-1]-10**9,10**9):
        if not display or a<display[0] or a+10**9>display[-1]:
            continue
        i,j = (bisect_left(t,x) for x in (a,a+10**9))
        if j<=i: continue
        fps.append(bisect_left(display,a+10**9)-bisect_left(display,a))
        tx.append((q[j]-q[i])*1e9/(s[j]-s[i]))
    corr = st.correlation(fps,tx) if len(set(fps))>1 and len(set(tx))>1 else float('nan')
    print(p.name,*[round(x,3) for x in (duration,n*1e9/(s[-1]-s[0]),(len(t)-1)/duration,
        100*(1-(len(t)-1)/n),max(delta(t))/1e6,max(delta(q))-1,
        st.mean(b-a for a,b in zip(s,values('received')))/1e6,errors(p/'after')-errors(p/'before'),
        average(r,'cpu'),average(r,'ram_used')/2**30,average(r,'gpu'),average(r,'vram'),
        st.mean(fps) if fps else float('nan'),corr)])
