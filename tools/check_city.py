#!/usr/bin/env python3
"""Summarize Simivo offscreen city traces and optionally check replay (Python 3.11+)."""

import argparse
import csv
from itertools import chain, zip_longest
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
        header = next(reader, None)
        if header and len(header) > len(HEADER):
            # Keep the original summary schema for existing users of check_city.
            # The extended parser independently validates the telemetry columns.
            from city_soak import read_trace as extended_rows
            yield from extended_rows(path)
            return
        if header != HEADER:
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
                if row[key].bit_length() > (128 if key.endswith("_ns") else 64):
                    raise ValueError(f"{where}: out of range {key}")
            if not re.fullmatch("[0-9a-f]{16}", row["state_hash"]):
                raise ValueError(f"{where}: invalid state_hash")
            yield row


def percentiles(samples):
    # Nearest rank: ceil(p * n / 100) - 1, using zero-based indices.
    ordered = sorted(samples)
    return {f"p{p}": ordered[(p * len(ordered) - 1) // 100] / 1e6 for p in (50, 95, 99)}


class Stats:
    def __init__(self):
        self.timing = {kind: {"frame": [], "sim": [], "traffic": []} for kind in ("rebuild", "other")}
        self.ticks = self.rss_samples = 0
        self.sums = dict.fromkeys(COUNTS + [s + "_ns" for s in STAGES] + ["rss_kib"], 0)
        self.peaks = dict.fromkeys(COUNTS + ["rss_kib", "hwm_kib"], 0)
        self.visible = []
        self.wall_ns = 0
        self.last = None

    def add(self, row, elapsed_ns):
        self.ticks += 1
        self.rss_samples += row["rss_kib"] > 0
        for stage, samples in self.timing["rebuild" if row["trees"] else "other"].items():
            samples.append(row[stage + "_ns"])
        if row["visible"] >= 0:
            self.visible.append(row["visible"])
        self.wall_ns += elapsed_ns
        for key in self.sums:
            self.sums[key] += row[key]
        for key in self.peaks:
            self.peaks[key] = max(self.peaks[key], row[key])
        self.last = row

    def summary(self):
        n = self.ticks
        sim = self.sums["sim_ns"]
        rebuild, other = self.timing["rebuild"], self.timing["other"]
        return {
            "ticks": n, "wall_s": self.wall_ns / 1e9,
            "frame_ms": percentiles(chain(rebuild["frame"], other["frame"])),
            "sim_ms": percentiles(chain(rebuild["sim"], other["sim"])),
            "by_step": {
                kind: {"ticks": len(group["sim"]), **{k + "_ms": percentiles(v) for k, v in group.items()}}
                for kind, group in self.timing.items()
            },
            "mean_ms": {s: self.sums[s + "_ns"] / n / 1e6 for s in STAGES},
            "sim_steps_per_s": n * 1e9 / sim,
            "offscreen_wall_steps_per_s": n * 1e9 / self.wall_ns,
            "passed": self.sums["moving"] + self.sums["arrived"],
            "arrived": self.sums["arrived"],
            "blocked_vehicle_step_ratio": self.sums["queued"] / (n * self.last["vehicles"]),
            "counts": {
                k: {"mean": self.sums[k] / n, "peak": self.peaks[k], "last": self.last[k]}
                for k in COUNTS
            },
            "visible": {"samples": len(self.visible), "min": min(self.visible), "max": max(self.visible)},
            # The producer writes zero when a /proc field is unavailable.
            "rss_samples": self.rss_samples,
            "rss_mean_kib": self.sums["rss_kib"] / self.rss_samples if self.rss_samples else None,
            "rss_end_kib": self.last["rss_kib"] or None,
            "rss_peak_kib": self.peaks["rss_kib"] or None, "hwm_peak_kib": self.peaks["hwm_kib"] or None,
            "last_state_hash": self.last["state_hash"],
        }


def check_counts(row, where):
    entities, vehicles = row["entities"], row["vehicles"]
    passed = row["moving"] + row["arrived"]
    if row["queued"] + passed != vehicles or row["backlog"]:
        raise ValueError(f"{where}: vehicle imbalance or nonzero backlog")
    # Four destination trees every 30 ticks, i.e. 40 trees per complete cycle.
    if row["trees"] != (4 if (row["tick"] - 1) % 30 == 0 else 0):
        raise ValueError(f"{where}: unexpected route trees")
    # Each passage needs a lookup. Rebuilds may also consult the previous tree.
    comparisons = row["lookups"] - passed
    limit = passed if row["trees"] and row["tick"] > 1 else 0
    if not (0 < row["queue_max"] <= vehicles and row["rerouted"] <= comparisons <= limit):
        raise ValueError(f"{where}: invalid queue_max, lookups or rerouted")
    if row["hub_a"] + row["hub_b"] > entities - vehicles or not 0 < row["hottest"] <= entities:
        raise ValueError(f"{where}: invalid pedestrian hubs or hottest bucket")
    # Bound the total from the nearest rank and the maximum.
    n = row["queries"]
    rank = (95 * n + 99) // 100
    p95, peak = row["p95_candidates"], row["max_candidates"]
    if not (
        n in (32, 320, 3200, 32000) and 0 < p95 <= peak <= entities
        and (n - rank) * p95 + peak <= row["candidates"] <= rank * p95 + (n - rank) * peak
        and 0 < row["hits"] <= row["candidates"]
    ):
        raise ValueError(f"{where}: invalid queries, candidates or hits")
    if row["hwm_kib"] and row["rss_kib"] > row["hwm_kib"]:
        raise ValueError(f"{where}: rss_kib exceeds hwm_kib")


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
        size = row["entities"], row["vehicles"]
        prev = self.overall.last
        if row["seed"] != 0x13579BDF or row["mode"] not in ("baseline", "parallel", "indexed", "packed", "optimized", "hot", "hold"):
            raise ValueError(f"{where}: invalid seed or mode")
        if prev and row["mode"] != prev["mode"]:
            raise ValueError(f"{where}: changing mode")
        if size not in SIZES or (prev and size != (prev["entities"], prev["vehicles"])):
            raise ValueError(f"{where}: invalid or changing population")
        check_counts(row, where)
        audit = tick == 1 or tick % 30 == 0
        if (row["visible"] >= 0) != audit or row["visible"] > row["entities"] or (row["verify_ns"] > 0) != audit:
            raise ValueError(f"{where}: invalid visible sample or verify_ns")
        # Attribute wall deltas, not cumulative times, to noncontiguous phase slices.
        elapsed = row["wall_ns"] - self.overall.wall_ns
        stages = [row[k] for k in ("traffic_ns", "ecs_ns", "space_ns", "hash_ns")]
        if not all(stages) or not row["gpu_ns"] or sum(stages) > row["sim_ns"]:
            raise ValueError(f"{where}: invalid simulation stage or GPU time")
        if row["frame_ns"] != row["sim_ns"] + row["gpu_ns"] or elapsed < row["frame_ns"] + row["verify_ns"]:
            raise ValueError(f"{where}: inconsistent wall or frame time")
        for stats in (self.overall, self.phases[phase], self.cycle):
            stats.add(row, elapsed)
        if tick % 300 == 0:
            self.cycles.append({"cycle": tick // 300, **self.cycle.summary()})
            self.cycle = Stats()

    def summary(self):
        # Keep actual cycle numbers across gaps; never fit a partial cycle or warmup.
        rss = [(c["cycle"], c["rss_mean_kib"]) for c in self.cycles[1:] if c["rss_samples"] == c["ticks"]]
        slope = linear_regression(*zip(*rss)).slope if len(rss) >= 3 else None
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
