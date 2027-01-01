#!/usr/bin/env python3
"""Summarize Simivo offscreen city traces and optionally check replay (Python 3.11+)."""

import argparse
import csv
from itertools import zip_longest
import json
import re
from statistics import linear_regression

HEADER = """tick entities vehicles queued moving arrived backlog state_hash phase seed mode
wall_ns frame_ns sim_ns traffic_ns ecs_ns space_ns hash_ns gpu_ns verify_ns queue_max trees
lookups rerouted queries candidates p95_candidates hottest hits visible rss_kib hwm_kib max_candidates hub_a hub_b""".split()
PHASES = "normal congestion hotspot_a hotspot_b recovery".split()
SIZES = {(4096, 410), (100000, 10000), (1000000, 100000)}
NUMERIC = [k for k in HEADER if k not in ("state_hash", "phase", "mode")]
REPLAY = [k for k in HEADER if k != "mode" and not k.endswith(("_ns", "_kib"))]
STAGES = "sim traffic ecs space hash gpu verify".split()
COUNTS = """queued moving arrived backlog queue_max trees lookups rerouted queries
candidates p95_candidates hottest hits max_candidates hub_a hub_b""".split()


def read_trace(path):
    with open(path, encoding="utf-8", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        if next(reader, None) != HEADER:
            raise ValueError(f"{path}: expected Simivo city CSV header")
        for tick, fields in enumerate(reader, 1):
            where = f"{path}: tick {tick}"
            if len(fields) != len(HEADER):
                raise ValueError(f"{where}: wrong column count")
            row = dict(zip(HEADER, fields))
            for key in NUMERIC:
                value = row[key]
                missing = key == "visible" and value == "-1"
                if not missing and not (value.isascii() and value.isdecimal()):
                    raise ValueError(f"{where}: invalid {key}: {value!r}")
                row[key] = int(value)
            if not re.fullmatch("[0-9a-f]{16}", row["state_hash"]):
                raise ValueError(f"{where}: invalid state_hash")
            yield row


def percentiles(samples):
    # Nearest rank: ceil(p * n / 100) - 1, using zero-based indices.
    ordered = sorted(samples)
    return {f"p{p}": ordered[(p * len(ordered) - 1) // 100] / 1e6 for p in (50, 95, 99)}


class Stats:
    def __init__(self):
        self.frames = []
        self.steps = []
        self.sums = dict.fromkeys(COUNTS + [s + "_ns" for s in STAGES] + ["rss_kib"], 0)
        self.peaks = dict.fromkeys(COUNTS + ["rss_kib", "hwm_kib"], 0)
        self.visible = []
        self.wall_ns = 0
        self.last = None

    def add(self, row, elapsed_ns):
        self.frames.append(row["frame_ns"])
        self.steps.append(row["sim_ns"])
        if row["visible"] >= 0:
            self.visible.append(row["visible"])
        self.wall_ns += elapsed_ns
        for key in self.sums:
            self.sums[key] += row[key]
        for key in self.peaks:
            self.peaks[key] = max(self.peaks[key], row[key])
        self.last = row

    def summary(self):
        n = len(self.frames)
        sim = self.sums["sim_ns"]
        return {
            "ticks": n, "wall_s": self.wall_ns / 1e9,
            "frame_ms": percentiles(self.frames), "sim_ms": percentiles(self.steps),
            "mean_ms": {s: self.sums[s + "_ns"] / n / 1e6 for s in STAGES},
            "sim_steps_per_s": n * 1e9 / sim if sim else None,
            "offscreen_wall_steps_per_s": n * 1e9 / self.wall_ns,
            "counts": {
                k: {"mean": self.sums[k] / n, "peak": self.peaks[k], "last": self.last[k]}
                for k in COUNTS
            },
            "visible": {"samples": len(self.visible), "min": min(self.visible), "max": max(self.visible)},
            "rss_mean_kib": self.sums["rss_kib"] / n, "rss_end_kib": self.last["rss_kib"],
            "rss_peak_kib": self.peaks["rss_kib"], "hwm_peak_kib": self.peaks["hwm_kib"],
            "last_state_hash": self.last["state_hash"],
        }


class Run:
    def __init__(self, path):
        self.path = path
        self.overall = Stats()
        self.phases = {phase: Stats() for phase in PHASES}
        self.cycle = Stats()
        self.cycles = []

    def add(self, tick, row):
        where = f"{self.path}: tick {tick}"
        phase = PHASES[(tick - 1) % 300 // 60]
        if row["tick"] != tick or row["phase"] != phase:
            raise ValueError(f"{where}: expected consecutive tick in phase {phase}")
        if row["seed"] != 0x13579BDF or not row["mode"]:
            raise ValueError(f"{where}: invalid seed or mode")
        size = row["entities"], row["vehicles"]
        prev = self.overall.last
        if size not in SIZES or (prev and size != (prev["entities"], prev["vehicles"])):
            raise ValueError(f"{where}: invalid or changing population")
        if row["queued"] + row["moving"] + row["arrived"] != row["vehicles"] or row["backlog"]:
            raise ValueError(f"{where}: vehicle imbalance or nonzero backlog")
        if (row["visible"] >= 0) != (tick == 1 or tick % 30 == 0):
            raise ValueError(f"{where}: unexpected or missing visible sample")
        # Attribute wall deltas, not cumulative times, to noncontiguous phase slices.
        elapsed = row["wall_ns"] - self.overall.wall_ns
        if elapsed <= 0 or row["frame_ns"] < row["sim_ns"]:
            raise ValueError(f"{where}: inconsistent wall or frame time")
        for stats in (self.overall, self.phases[phase], self.cycle):
            stats.add(row, elapsed)
        if tick % 300 == 0:
            self.cycles.append({"cycle": tick // 300, **self.cycle.summary()})
            self.cycle = Stats()

    def summary(self):
        # Fit observed cycle means only, with at least three cycles after warmup.
        rss = [cycle["rss_mean_kib"] for cycle in self.cycles[1:]]
        slope = linear_regression(range(2, len(rss) + 2), rss).slope if len(rss) >= 3 else None
        return {
            **{k: self.overall.last[k] for k in ("entities", "vehicles", "seed", "mode")},
            "overall": self.overall.summary(),
            "phases": {phase: stats.summary() for phase, stats in self.phases.items()},
            "cycles": self.cycles, "rss_trend_kib_per_cycle": slope,
        }


def analyze(path, compare):
    runs = [Run(path)] if compare is None else [Run(path), Run(compare)]
    tick = 0
    for tick, rows in enumerate(zip_longest(*(read_trace(run.path) for run in runs)), 1):
        if None in rows:
            raise ValueError(f"tick {tick}: trace lengths differ")
        if len(rows) == 2:
            for key in REPLAY:
                if rows[0][key] != rows[1][key]:
                    raise ValueError(f"tick {tick}: {key}: {rows[0][key]} != {rows[1][key]}")
        for run, row in zip(runs, rows):
            run.add(tick, row)
    if not tick or tick % 300:
        raise ValueError(f"expected whole 300-tick cycles, got {tick} ticks")
    report = runs[0].summary()
    if len(runs) == 2:
        report.update(matched_ticks=tick, compare=runs[1].summary())
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", metavar="INPUT.csv")
    parser.add_argument("--compare", metavar="SECOND.csv")
    args = parser.parse_args()
    try:
        print(json.dumps(analyze(args.input, args.compare), allow_nan=False))
    except (OSError, csv.Error, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
