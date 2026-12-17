import csv, math, statistics, sys
from pathlib import Path

def stats(label, values):
    x = sorted(values)
    if x:
        print(label, *(round(v, 4) for v in
              (min(x), statistics.mean(x), statistics.median(x), x[math.ceil(.95*len(x))-1], max(x))))

for path in map(Path, sys.argv[1:]):
    def read(name):
        with (path/(name+'.csv')).open() as f:
            return list(csv.DictReader(f))
    frames = read('frames')
    if len(frames)<2 or len({r['gid'] for r in frames})!=1:
        sys.exit('Need >=2 frames from a single writer')
    def col(k):
        return [int(r[k]) for r in frames]
    def diff(k):
        x = col(k)
        return [b-a for a,b in zip(x,x[1:])]
    seq = diff('seq')
    if min(seq)<=0 or max(col('seq'))>=2**64-1:
        sys.exit('Sequence unavailable or nonmonotonic')
    seconds = sum(diff('mono'))/1e9
    print(path, len(frames), seconds, 'rx Hz', len(seq)/seconds,
          'writer Hz', sum(seq)*1e9/sum(diff('source')), 'missing', sum(seq)-len(seq),
          'fraction',1-len(seq)/sum(seq),'lost event delta',sum(diff('lost')))
    print('invalid',sum(s<=0 or n>=10**9 for s,n in zip(col('stamp'),col('nsec'))),
          'nonincreasing',sum(d<=0 for d in diff('stamp')), 'max seq step',max(seq))
    print('min mean median p95 max (times in ms)')
    for k in ['mono','stamp','source']:
        stats(k,[v/1e6 for v in diff(k)])
        stats(k+' consecutive',[v/1e6 for v,d in zip(diff(k),seq) if d==1])
    for a,b in [('wall','stamp'),('received','source'),('wall','received')]:
        stats(a+'-'+b,[(v-u)/1e6 for v,u in zip(col(a),col(b))])
    resources = read('resources')
    for k in resources[0]:
        if k not in ('mono','top','driver'):
            stats(k,[float(r[k])/(2**30 if k.startswith('ram') else 1) for r in resources])
