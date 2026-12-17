"""Report the first acceleration to brake event in the short LINK94 trial."""
import json,sys,math
from pathlib import Path
import numpy as np
d=Path(sys.argv[1])
events=[json.loads(l) for l in open(d/'metrics.jsonl')]
def stream(topic):
    return [m for m in events if m['topic']==topic]
drive=stream('drive')
start=next(m['t'] for m in drive if m['accel']>.05)
stop=next(m['t'] for m in stream('lattice') if m['t']>start and m['stop'])
brake=next(m['t'] for m in drive if m['t']>=stop and m['brake']>=.9)
end=brake+1
for topic in ('drive','lattice','raw','tracks','collision'):
    rows=[m for m in stream(topic) if start<=m['t']<=end]
    if len(rows)<2:continue
    dt=np.diff([m['t'] for m in rows])
    print(topic,len(rows),round(1/dt.mean(),3),'Hz max gap ms',round(dt.max()*1000,2))
    if topic=='collision':print('contacts',sum(m['count'] for m in rows))
    if topic=='raw':print('lost delta',rows[-1]['lost']-rows[0]['lost'])
ego=[m for m in stream('ego') if start<=m['t']<=end]
feedback=next(m for m in ego if m['t']>=brake and m['brake']>=.8)
print('Lattice STOP receipt to brake receipt ms',(brake-stop)*1000)
print('brake receipt to pedal >=0.8 ms',(feedback['t']-brake)*1000)
print('peak km/h',max(m['v'] for m in ego)*3.6,'min vx',min(m['vx'] for m in ego))
print('max excursion',max(math.hypot(m['x']-ego[0]['x'],m['y']-ego[0]['y']) for m in ego))
print('cone lower bound',min(m['clearance'] for m in ego if m['clearance'] is not None))
print('final speed brake',ego[-1]['v'],ego[-1]['brake'])
