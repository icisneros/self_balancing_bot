"""Decode the handheld's ASCII stream, keeping out-of-range data for diagnosis."""
from collections import Counter
from pathlib import Path
import re
import sys

FRAME = re.compile(rb"S(-?[0-9]{1,5}),(-?[0-9]{1,5}),([01]),([01])N")

def analyze(path):
    pairs = [line.split() for line in Path(path).read_text().splitlines()]
    data = bytes(int(b,16) for _,b in pairs)
    matches = list(FRAME.finditer(data))
    print("bytes",len(data),"frames",len(matches),"unmatched bytes",
          len(data)-sum(len(m[0]) for m in matches))
    if not matches:
        print(data[:100])
        return
    commands = [(int(pairs[m.start()][0]), *map(int,m.groups())) for m in matches]
    print("X and Y ranges",[(min(a),max(a)) for a in list(zip(*commands))[1:3]])
    print("outside +/-255",sum(max(abs(x),abs(y))>255 for _,x,y,c,z in commands))
    print("C,Z",Counter((c,z) for _,x,y,c,z in commands))
    print("Loop range / frames / representative message")
    start = 0
    for i in range(1,len(commands)+1):
        if (i == len(commands) or commands[i][0]-commands[i-1][0]>50
                or commands[i][3:]!=commands[i-1][3:]):
            print(commands[start][0],commands[i-1][0],i-start,matches[(start+i)//2][0].decode())
            start=i

if __name__ == "__main__":
    analyze(sys.argv[1])
