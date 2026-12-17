"""Passive analysis of a dedicated, independently labelled MORAI stop."""
import argparse
import bisect
import json
import math
from pathlib import Path


def measure(events, kmh, pedal):
    ego = [e for e in events if e['topic']=='ego']
    drive = [e for e in events if e['topic']=='drive']
    starts = [b for a,b in zip(drive,drive[1:]) if a['brake']<=.01 and b['brake']>.01]
    if len(starts)!=1:
        raise ValueError('select exactly one brake event including approach')
    t = starts[0]['t']
    times = [e['t'] for e in ego]
    i = bisect.bisect_left(times,t)
    if i<2 or i>=len(ego) or times[0]>t-.5:
        raise ValueError('missing approach')
    before = [e['v'] for e in ego[:i] if e['t']>=t-.5]
    if not before or any(abs(v*3.6-kmh)>.5 for v in before) or max(before)-min(before)>.08:
        raise ValueError('unstable approach or wrong speed')
    v0 = sum(before)/len(before)
    onset = stop = None
    for j in range(i,len(ego)):
        if onset is None and j>=i+2 and all(e['v']<v0-.05 for e in ego[j-2:j+1]):
            onset=j-2
        if ego[j]['v']>.05:
            stop=None
        elif stop is None:
            stop=j
        elif times[j]-times[stop]>=.5:
            break
    else:
        raise ValueError('no sustained stop')
    if onset is None or stop<=onset:
        raise ValueError('unresolved onset')
    seq = [e for e in ego[:j+1] if e['t']>=t-.6]
    cmd = [e for e in drive if t-.5<=e['t']<=times[stop]]
    for stream in (seq,cmd):
        if (not stream or stream[0]['t']>t-.4 or stream[-1]['t']<times[stop]-.1 or
            any(not 0<b['t']-a['t']<=.1 for a,b in zip(stream,stream[1:]))):
            raise ValueError('receipt gap')
    if any(e['vx']<-.05 for e in seq) or ego[i-1]['vx']<=0:
        raise ValueError('reverse travel')
    if any(not 0<b['stamp']-a['stamp']<=100000000 for a,b in zip(seq,seq[1:])):
        raise ValueError('ego timestamp gap')
    if any(abs(e['wall_ns']-e['stamp'])>100000000 for e in seq+cmd):
        raise ValueError('clock skew or stale feedback')
    if any(e['brake']>.01 for e in cmd if e['t']<t) or any(
        abs(e['brake']-pedal)>.03 or e['accel']>.01 for e in cmd if e['t']>=t):
        raise ValueError('unexpected command profile')
    if any(e['topic']=='collision' and t-.5<=e['t']<=times[j] and e['count'] for e in events):
        raise ValueError('collision')
    feedback=next((e for e in ego[i:stop+1] if e['brake']>=pedal*.8),None)
    if feedback is None:
        raise ValueError('no pedal response')
    def dist(a,b):
        return math.hypot(a['x']-b['x'],a['y']-b['y'])
    def length(k):
        return sum(dist(a,b) for a,b in zip(ego[k:stop],ego[k+1:stop+1]))
    total=length(i)+dist(ego[i-1],ego[i])*(times[i]-t)/(times[i]-times[i-1])
    braking=length(onset)
    if not .01<braking<=total or not all(math.isfinite(e[k]) for e in seq for k in ('x','y','v','brake')):
        raise ValueError('invalid travel')
    source_ms=(ego[onset]['stamp']-starts[0]['stamp'])/1e6
    if source_ms<0:
        raise ValueError('onset precedes brake')
    return dict(source_speed_drop_ms=source_ms,kmh=v0*3.6,pedal=pedal,feedback_ms=(feedback['t']-t)*1000,
                speed_drop_ms=(times[onset]-t)*1000,command_to_stop_m=total,
                onset_to_stop_m=braking,mean_decel_mps2=(ego[onset]['v']-ego[stop]['v'])/
                (times[stop]-times[onset]),assumed_budget_m=.7*v0+v0*v0/1.6)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('file',type=Path)
    p.add_argument('mode',choices=['normal','emergency'])
    p.add_argument('kmh',type=int,choices=[5,10,15,20])
    p.add_argument('pedal',type=float)
    args=p.parse_args()
    if not .05<=args.pedal<=1:
        p.error('expected brake command 0.05..1')
    try:
        result=measure([json.loads(line) for line in args.file.read_text().splitlines()],args.kmh,args.pedal)
    except ValueError as exc:
        p.error(str(exc))
    print(json.dumps(dict(mode=args.mode,**result),allow_nan=False))
