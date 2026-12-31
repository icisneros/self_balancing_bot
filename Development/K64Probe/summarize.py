"""Check continuity and cumulative error counters for one completed K64F run."""
from pathlib import Path
import sys

def summarize(path):
    lines = Path(path).read_text().splitlines()
    mode = lines[0].split()[1]
    if mode not in ('imu', 'shield') or not lines[0].endswith('stage 2'):
        raise ValueError('Missing successful startup')
    names = lines[3].split()
    rows = []
    for line in lines[4:]:
        fields = line.split()
        if len(fields) != len(names):
            raise ValueError('Incomplete report')
        rows.append(dict(zip(names, [float(fields[0])] + list(map(int, fields[1:])))))
    if len(rows)<2:
        raise ValueError('Insufficient reports')
    print(mode, len(rows), 'snapshots, final', rows[-1])
    for key in ('sec','loops','freshA','freshG'):
        delta=[b[key]-a[key] for a,b in zip(rows,rows[1:])]
        print(key, 'interval min/max', round(min(delta),3),round(max(delta),3))
    for key in ('errors','wrongA','wrongG','wrongMode','rxErrors','invalid1','invalid2'):
        if key not in names:
            continue
        first = next((r for r in rows if r[key]),None)
        if first:
            print('First',key,first)
    for key in ('ax','ay','az','gx','gy','gz'):
        values = [r[key] for r in rows]
        print(key,'sampled min/mean/max',min(values),round(sum(values)/len(values),2),max(values))

if __name__ == '__main__':
    for path in sys.argv[1:]:
        summarize(path)
