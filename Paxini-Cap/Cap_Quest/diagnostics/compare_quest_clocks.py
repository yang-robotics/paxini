"""Compare Quest minus host wall time with SDK minus host poll time (ms).

Start PC Service and connect the Quest client first. Use USB ADB for the
reference clock. The residual includes polling, transport and SDK semantics.
"""
import argparse
import json
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from statistics import median, quantiles

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "capture"))
import quest3


def stats(values):
    cuts = quantiles(values, n=100, method="inclusive")
    return {f"p{p}": cuts[p-1] for p in (5, 50, 95, 99)}


def reference(adb):
    rows = []
    with subprocess.Popen(adb + ["shell", "-T", "while read x; do date +%s%N; done"],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        for _ in range(60):
            start = time.time_ns()
            proc.stdin.write(b"x\n")
            proc.stdin.flush()
            reply = proc.stdout.readline()
            end = time.time_ns()
            rows.append((start, int(reply), end))
        proc.stdin.close()
        proc.wait(timeout=5)
    best = sorted(rows, key=lambda row: row[2]-row[0])[:12]
    lo = max(q-b for a, q, b in rows)
    hi = min(q-a for a, q, b in rows)
    if lo > hi:
        raise RuntimeError("Clock offset inconsistent within ADB burst")
    estimate = median(q-(a+b)//2 for a, q, b in best)
    return dict(host_ns=rows[len(rows)//2][0], quest_minus_host_ms=estimate/1e6,
                bounds_ms=[lo/1e6, hi/1e6], min_rtt_ms=(best[0][2]-best[0][0])/1e6,
                host_quest_host_ns=rows)


def compare(before, after, samples):
    updates = []
    last = None
    for host, sdk in samples:
        if sdk <= 0 or sdk == last:
            continue
        if last is not None and sdk < last:
            raise RuntimeError("SDK clock moved backwards")
        last = sdk
        f = (host-before["host_ns"])/(after["host_ns"]-before["host_ns"])
        offset = (1-f)*before["quest_minus_host_ms"] + f*after["quest_minus_host_ms"]
        delta = (sdk-host)/1e6
        updates.append((delta, offset-delta))
    result = dict(polls=len(samples), updates=len(updates),
                  invalid=sum(s <= 0 for _, s in samples))
    if len(updates) >= 2:
        result.update(sdk_minus_host_ms=stats([d for d, _ in updates]),
                      host_minus_corrected_sdk_ms=stats([r for _, r in updates]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--adb", default="adb")
    parser.add_argument("--serial", required=True)
    parser.add_argument("--duration", type=float, default=30)
    args = parser.parse_args()
    if not 0 < args.duration < float("inf"):
        parser.error("--duration must be positive and finite")
    adb = [args.adb, "-s", args.serial]
    reader = quest3.XrtReader(quest3.import_sdk())
    samples = []
    try:
        time.sleep(1)
        before = reference(adb)
        tick = time.monotonic()
        stop = tick + args.duration
        while time.monotonic() < stop:
            start = time.time_ns()
            sample = reader.collect_sample(len(samples)+1)
            host = (start+time.time_ns())//2
            samples.append((host, int(sample["sdk_timestamp_ns"] or 0)))
            tick = max(tick+1/120, time.monotonic())
            time.sleep(max(0, tick-time.monotonic()))
        after = reference(adb)
    finally:
        reader.close()
    folder = Path("clock_probe") / datetime.now().strftime("compare_%Y%m%d_%H%M%S")
    folder.mkdir(parents=True)
    raw = dict(serial=args.serial, before=before, after=after, host_sdk_ns=samples)
    (folder/"raw.json").write_text(json.dumps(raw))
    report = compare(before, after, samples)
    for name, ref in (("before", before), ("after", after)):
        report[name] = {k: v for k, v in ref.items() if k != "host_quest_host_ns"}
    (folder/"comparison.json").write_text(json.dumps(report, indent=2))
    print(folder, report)
    if report["updates"] < 2:
        sys.exit("No continuous SDK data. Wake Quest and connect XRoboToolkit.")


if __name__ == "__main__":
    main()
