"""Summarize a simulator trial, distinguishing missing observations from success."""
from pathlib import Path
import json,sys
import numpy as np

def errors(p):
    h,v=map(str.split,p.read_text().splitlines())
    return int(v[h.index('RcvbufErrors')])

def summary(path):
    print(path)
    if (path/'end').exists():print('host UDP RcvbufErrors',errors(path/'end')-errors(path/'start'))
    objs=[json.loads(s) for s in (path/'objects.jsonl').read_text().splitlines() if s.startswith('{')]
    if len(objs)>1:
        dt=np.diff([o['stamp'] for o in objs])/1e6
        print('adapter Hz, max stamp gap ms, detector DDS lost delta',
              round(1000/np.mean(dt),3),max(dt),objs[-1]['lost']-objs[0]['lost'])
        for field in ['process_ms','age_ms']:
            print(field,'median/p95/max',np.percentile([o[field] for o in objs],[50,95,100]).round(2))
    if not (path/'metrics.jsonl').exists():return
    streams={}
    for line in (path/'metrics.jsonl').read_text().splitlines():
        m=json.loads(line)
        streams.setdefault(m['topic'],[]).append(m)
    ego=streams.get('ego',[])
    drive=streams.get('drive',[])
    lattice=streams.get('lattice',[])
    for events in [drive,lattice]:
        if len(events)>1:
            print(events[0]['topic'],'Hz',round((len(events)-1)/(events[-1]['t']-events[0]['t']),3))
    if not ego:return
    xy=np.array([[e['x'],e['y']] for e in ego])
    span=np.max(np.linalg.norm(xy-xy[0],axis=1))
    print('ego excursion m',span,'peak km/h',max(e['v'] for e in ego)*3.6)
    if span<1 or not drive:
        print('NO DRIVING TRIAL')
        return
    tracked=[m for m in streams.get('tracks',[]) if m['cones'] and m['frame']=='map']
    if tracked:print('first confirmed cone ego range m',min(d for i,d in tracked[0]['cones']))
    avoid=[m for m in lattice if m['state']=='AVOID_LEFT' and not m['stop']]
    if avoid:
        t=avoid[0]['t']
        near=min(tracked,key=lambda a:abs(a['t']-t),default=None)
        if near and abs(near['t']-t)<.25:print('avoidance start ego range m',min(d for i,d in near['cones']))
        print('returned to FOLLOW with zero offset',any(m['t']>avoid[-1]['t'] and m['state']=='FOLLOW' and
              not m['stop'] and abs(m['offset'])<.01 for m in lattice))
    print('min measured body clearance bound m',min((e['clearance'] for e in ego if e['clearance'] is not None),default=None))
    print('collision messages with contacts',sum(e['count']>0 for e in streams['collision']) if 'collision' in streams else 'unknown')
    ts=np.array([d['t'] for d in drive])
    waits=[]
    for event in lattice:
        i=np.searchsorted(ts,event['t'])
        if 0<i<len(ts):waits.append((ts[i]-event['t'])*1000)
    if waits:print('bundle to next command receipt ms (not actuator response)',np.percentile(waits,[50,95,100]))

if __name__=='__main__':
    for p in sys.argv[1:]:summary(Path(p))
