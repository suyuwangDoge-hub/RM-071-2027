"""Compare t75_replay detection logs with one-to-one center matching."""
import math, statistics, sys
def load(path):
    rows=[]
    for line in open(path,encoding='utf8'):
        if line.startswith('device='):print(line.strip())
        if line.startswith('det '):
            _,i,c,k,x,y,p=line.split()
            rows.append((int(i),int(c),int(k),float(x),float(y),float(p)))
    return rows
a,b=map(load,sys.argv[1:3])
matches=[]
used=set()
for x in a:
    choices=[(math.hypot(x[3]-y[3],x[4]-y[4]),j) for j,y in enumerate(b)
             if j not in used and x[:3]==y[:3]]
    if choices:
        d,j=min(choices)
        if d<=10:
            used.add(j)
            matches.append(d)
print('same frame/color/class within 10px',len(matches),'CPU only',len(a)-len(matches),
      'NPU only',len(b)-len(matches),'median distance',statistics.median(matches) if matches else None)
