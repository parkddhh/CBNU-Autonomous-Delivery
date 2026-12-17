from pathlib import Path
import csv
def score(mode):
    p=Path('validation/dds/k16_'+mode)
    rows=list(csv.DictReader((p/'data/frames.csv').open()))
    t=[int(r['mono']) for r in rows]
    q=[int(r['seq']) for r in rows]
    dt=(t[-1]-t[0])/1e9
    assert dt>=60 and len({r['gid'] for r in rows})==1
    assert all(b>a for a,b in zip(q,q[1:]))
    loss=1-(len(q)-1)/(q[-1]-q[0])
    gap=max(b-a for a,b in zip(t,t[1:]))/1e6
    burst=max(b-a-1 for a,b in zip(q,q[1:]))
    ok=loss<.01 and gap<=200 and burst<=1 and (len(q)-1)/dt>=9
    return (not ok,loss,burst,gap)
print(min(['udp4','udp8','udp16'],key=score))
