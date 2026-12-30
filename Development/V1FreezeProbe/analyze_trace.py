"""Analyze a timestamped TRACE_FIFO capture including traces after the last full report."""
import math
import struct
import sys
from collections import Counter
from pathlib import Path


def quaternion_norm(hex_words):
    words = struct.unpack(">hhhh", bytes.fromhex(hex_words))
    return math.sqrt(sum(x*x for x in words)) / 16384


def distribution(samples):
    if not samples:
        return "-"
    values = sorted(samples)
    return tuple(round(values[int((len(values)-1)*p)], 6) for p in (0, .5, .95, .99, 1))


def analyze(path):
    ready = False
    traces, reports = [], []
    sizes, remainders = Counter(), Counter()
    frames = partial = 0
    with open(path) as source:
        for line in source:
            if not line.endswith("\n"):
                break
            stamp, elapsed, text = line.rstrip("\n").split("\t", 2)
            if text == "READY":
                if ready:
                    raise ValueError("Unexpected reboot")
                ready = True
                continue
            if not ready or text.startswith("MARK "):
                continue
            if text.startswith("ms="):
                fields = dict(pair.split("=") for pair in text.split())
                if (frames, partial) != (int(fields['frames']), int(fields['partial'])):
                    raise ValueError(f"{stamp} trace totals disagree with firmware")
                reports.append((len(traces), fields))
                continue
            tag, count, lag, data, stage, *words = text.split()
            count, lag, data, stage = map(int, (count, lag, data, stage))
            if tag != "D" or (not stage and count < 1024 and len(words) != count // 42):
                raise ValueError(f"Unexpected trace at {stamp}")
            frames += len(words)
            partial += int(count < 1024 and count % 42 != 0)
            traces.append((stamp, count, lag, data, stage, [quaternion_norm(w) for w in words]))
    end, last = reports[-1]
    print(len(reports), 'reports', end, 'services through last report', last)
    print(len(traces)-end, 'additional services after last report')
    norms = {False: [], True: []}
    lags, starts = [], []
    bad = 0
    previous = None
    transitions = []
    runs = Counter()
    for stamp, count, lag, data, stage, qs in traces:
        if stage:
            print('failure', stamp, count, stage)
        if count >= 1024:
            continue
        sizes[count] += 1
        rem = count % 42
        remainders[rem] += 1
        if rem != previous:
            transitions.append((stamp, count, rem))
            runs[rem] += 1
            previous = rem
        if lag:
            lags.append(lag)
        if data:
            starts.append(data)
        norms[bool(rem)].extend(qs)
        for q in qs:
            if abs(q-1) > .02:
                bad += 1
                if bad <= 3:
                    print('outside screen', stamp, count, q)
    print('counts', sizes, 'remainders', remainders, 'runs', runs)
    print('first transitions', transitions[:8], 'last', transitions[-3:])
    print('min/median/p95/p99/max in us, edge to count', distribution(lags),
          'edge to first data', distribution(starts))
    for rem, values in norms.items():
        print('nonzero remainder', rem, 'quaternions', len(values),
              'norm', distribution(values), 'outside 0.98-1.02', sum(abs(q-1) > .02 for q in values))


if __name__ == '__main__':
    analyze(Path(sys.argv[1]))
