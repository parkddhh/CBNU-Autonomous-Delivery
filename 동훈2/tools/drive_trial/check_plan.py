"""Additional passive checks before a LINK94 preview can be considered ready."""
import json
import sys
import time
from pathlib import Path


def check(folder):
    path=json.loads((folder/'path.json').read_text())
    if path['status']!='ok' or path['start']['distance_m']>1:
        raise ValueError(f"route start error {path['start']['distance_m']:.3f} m")
    logs=Path((folder/'lidar.log').read_text().splitlines()[0])
    events=[json.loads(s) for s in (logs/'metrics.jsonl').read_text().splitlines()]
    for topic,n in [('lattice',10),('ego',25)]:
        rows=[e for e in events if e['topic']==topic][-n:]
        if len(rows)!=n or time.monotonic()-rows[-1]['t']>.2 or any(
                not 0<b['t']-a['t']<.2 for a,b in zip(rows,rows[1:])):
            raise ValueError(f'missing or stale {topic}')
        if topic=='lattice' and any(e['stop'] or not 0<e['speed']<=5/3.6+.001 for e in rows):
            raise ValueError('Lattice inhibited or invalid speed')
        if topic=='ego' and any(not(e['v']<.15 and e['brake']>=.8) for e in rows):
            raise ValueError('stationary brake not confirmed')


if __name__=='__main__':
    try:
        check(Path(sys.argv[1]))
    except (OSError,ValueError,KeyError,IndexError) as e:
        raise SystemExit(f'BLOCKED: {e}')
