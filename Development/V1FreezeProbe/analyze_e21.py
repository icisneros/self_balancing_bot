"""Summarize a single E2.1 timestamped serial capture, ignoring pre-READY data."""
from collections import Counter
from pathlib import Path
import sys


def summarize(path):
    rows = []
    started = False
    hist = Counter()
    for line in Path(path).read_text().splitlines():
        stamp, _, msg = line.split("\t", 2)
        if msg == "READY":
            if started:
                raise ValueError("Split capture at reboot")
            started = True
        if not started or not msg.startswith("ms="):
            continue
        fields = dict(pair.split("=", 1) for pair in msg.split())
        for pair in fields["hist"].split(","):
            if pair:
                rem, n = map(int, pair.split(":"))
                if not 0 <= rem < 42:
                    raise ValueError("Remainder outside packet")
                hist[rem] += n
        if sum(hist.values()) - hist[0] != int(fields["partial"]):
            raise ValueError(f"Incomplete histogram through {stamp}")
        rows.append((stamp, fields))
    if not rows:
        raise ValueError("No full reports")
    print(len(rows), "reports. Last", rows[-1])
    for key in ("partial", "bad", "latched", "errors"):
        for stamp, fields in rows:
            if int(fields[key]):
                print("First", key, stamp, fields)
                break
    last = rows[-1][1]
    print("Remainder histogram", sorted(hist.items()))
    print("Remainder, reads, failed norm", "nonzero", last["remQ"], last["remBad"],
          "zero", int(last["frames"])-int(last["remQ"]), int(last["bad"])-int(last["remBad"]))
    for key in ("countUs", "dataUs"):
        intervals = [list(map(int, d[key].split("/"))) for _, d in rows]
        intervals = [r for r in intervals if r[0]]
        if intervals:
            count = sum(r[0] for r in intervals)
            mean = sum(r[0]*r[2] for r in intervals)/count
            print(key, "samples/min/approximate mean/max", count, min(r[1] for r in intervals),
                  round(mean, 1), max(r[3] for r in intervals))


if __name__ == "__main__":
    summarize(sys.argv[1])
