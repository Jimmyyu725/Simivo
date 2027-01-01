#!/usr/bin/env python3
"""Run the ECS benchmark sequentially, rotating the order to limit warm-cache bias."""

import argparse
import json
from pathlib import Path
from statistics import median
import subprocess

ROOT = Path(__file__).resolve().parents[1]
MODES = ("serial", "dense", "parallel", "compact")


def build():
    output = subprocess.check_output(
        ["cargo", "build", "--locked", "--release", "-p", "simivo-bevy",
         "--example", "ecs_scale", "--message-format=json"],
        cwd=ROOT, text=True,
    )
    for line in output.splitlines():
        entry = json.loads(line)
        if entry.get("target", {}).get("name") == "ecs_scale" and entry.get("executable"):
            return Path(entry["executable"])
    raise RuntimeError("cargo did not identify the ecs_scale executable")


def trial(binary, mode, count, ticks):
    out = subprocess.check_output([str(binary), mode, str(count), str(ticks)], cwd=ROOT, text=True)
    data = dict(field.split("=", 1) for field in out.split())
    if (data["mode"], int(data["entities"]), int(data["ticks"])) != (mode, count, ticks):
        raise RuntimeError(f"unexpected benchmark response: {out}")
    return {k: v if k in ("mode", "checksum") else int(v) for k, v in data.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", nargs="+", type=int, default=[10_000, 100_000, 1_000_000])
    parser.add_argument("--ticks", type=int, default=128)
    parser.add_argument("--rounds", type=int, default=8, help="prefer multiples of four")
    args = parser.parse_args()
    if not 1 <= args.rounds <= 100 or not 1 <= args.ticks <= 10_000:
        parser.error("use 1..100 rounds and 1..10000 ticks")
    if not all(1 <= n <= 2_000_000 for n in args.sizes):
        parser.error("each size must be in 1..2000000")
    binary = build()
    for size in args.sizes:
        runs = {mode: [] for mode in MODES}
        for i in range(args.rounds):
            start = i % len(MODES)
            for mode in MODES[start:] + MODES[:start]:
                row = trial(binary, mode, size, args.ticks)
                row["round"] = i + 1
                runs[mode].append(row)
                print(json.dumps(row), flush=True)
        if len({(r["checksum"], r["seed"], r["warmup"]) for rows in runs.values() for r in rows}) != 1:
            raise RuntimeError(f"divergent simulation for {size} entities")
        for mode, rows in runs.items():
            result = {k: median(r[k] for r in rows) for k in ("workers", "payload_bytes", "setup_ns", "elapsed_ns", "p50_ns", "p95_ns")}
            print(json.dumps({"summary": mode, "entities": size, "rounds": args.rounds, **result}))


if __name__ == "__main__":
    main()
