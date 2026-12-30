"""Summarize one FIFO_TRIAL capture from the new boot, including startup faults."""
import sys
from collections import Counter
from pathlib import Path


def summarize(path):
    lines = Path(path).read_text().splitlines()
    boot = [i for i, line in enumerate(lines) if "BOOT hz=" in line]
    if len(boot) != 1:
        raise ValueError(f"Expected one boot, found {len(boot)}")
    messages = [line.split("\t", 2)[2] for line in lines[boot[0]:]]
    if "READY" not in messages:
        print("No READY", *messages[:15], sep="\n")
        return
    start = messages.index("READY")
    mode = int(messages[start-1].split("FIFO_TRIAL=")[1])
    if "shield=1 afterHz=100000 runHz=100000" not in messages[:start]:
        raise ValueError("Check shield and clock")
    rows = []
    controls = Counter()
    warnings = set()
    for msg in messages[start+1:]:
        if not msg.startswith("ms="):
            warnings.add(msg)
            continue
        row = dict(pair.split("=", 1) for pair in msg.split())
        if int(row["mode"]) != mode or row["ready"] != "1":
            raise ValueError("Unexpected mode or readiness")
        if rows and not 950 <= int(row["ms"]) - int(rows[-1]["ms"]) <= 1100:
            warnings.add("Device report spacing outside 950-1100 ms")
        controls[row["ctrl"]] += 1
        rows.append(row)
    print("Mode", mode, "reports", len(rows), "control snapshots", controls)
    for warning in sorted(warnings):
        print("Check:", warning)
    if not rows:
        return
    last = rows[-1]
    print("Final", last)
    for key in ("latched", "bad", "partial", "errors", "preFail", "postFail",
                "changed", "gapAt", "shieldErrors"):
        first = next((r for r in rows if int(r[key])), None)
        if first:
            print("First", key, first["ms"], "ms", first["first"], first["ctrl"])
    print("Total unacknowledged reset attempts excluding skips",
          (int(last["tries"])-int(last["skip"]))*mode-int(last["ack"]))
    print("IRQ minus completed reads", int(last["irq"])-int(last["frames"]))


if __name__ == "__main__":
    summarize(sys.argv[1])
