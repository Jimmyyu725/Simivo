#!/usr/bin/env python3
"""Audit City CSV traces, compare deterministic replay and report soak metrics (Python 3.11+)."""

import argparse
from array import array
import csv
from itertools import zip_longest
import json
import re
from statistics import linear_regression


HEADER = """tick entities vehicles queued moving arrived backlog state_hash phase seed mode
wall_ns frame_ns sim_ns traffic_ns ecs_ns space_ns hash_ns gpu_ns verify_ns queue_max trees
lookups rerouted queries candidates p95_candidates hottest hits visible rss_kib hwm_kib max_candidates hub_a hub_b""".split()
DETAIL = "index_ns filter_ns digest_ns road_ns select_ns commit_ns".split()
SPARSE = "anon_kib dirty_kib cgroup_bytes live_bytes live_allocs".split()
EXTENDED = HEADER + DETAIL + SPARSE
MEMORY = ["rss_kib", "hwm_kib"] + SPARSE
REPLAY = [k for k in HEADER if k != "mode" and k not in MEMORY and not k.endswith("_ns")]
STAGES = "sim_ns traffic_ns ecs_ns space_ns hash_ns gpu_ns verify_ns".split() + DETAIL
COUNTS = "queued queue_max moving arrived queries candidates hits hottest hub_a hub_b".split()
TOTALS = STAGES + COUNTS
PHASES = "normal congestion hotspot_a hotspot_b recovery".split()
MODES = {"baseline", "parallel", "indexed", "packed", "optimized", "hot", "hold"}
SIZES = {(4096, 410), (100_000, 10_000), (1_000_000, 100_000)}
CYCLE = 300
SEAM = 16


def validate(row, tick, previous, where):
    phase = PHASES[(tick - 1) % CYCLE // 60]
    if row["tick"] != tick or row["phase"] != phase:
        raise ValueError(f"{where}: expected consecutive tick in phase {phase}")
    entities, vehicles = row["entities"], row["vehicles"]
    if (entities, vehicles) not in SIZES or row["seed"] != 0x13579BDF or row["mode"] not in MODES:
        raise ValueError(f"{where}: invalid population, seed or mode")
    if previous and any(row[k] != previous[k] for k in ("entities", "vehicles", "mode", "queries")):
        raise ValueError(f"{where}: changing population or mode")
    if not re.fullmatch("[0-9a-f]{16}", row["state_hash"]):
        raise ValueError(f"{where}: invalid state_hash")

    passed = row["moving"] + row["arrived"]
    if passed + row["queued"] != vehicles:
        raise ValueError(f"{where}: vehicle imbalance")
    if row["backlog"]:
        raise ValueError(f"{where}: nonzero clock backlog")
    if row["trees"] != (4 if (tick - 1) % 30 == 0 else 0):
        raise ValueError(f"{where}: unexpected route trees")
    comparisons = row["lookups"] - passed
    limit = passed if row["trees"] and tick > 1 else 0
    if not (0 < row["queue_max"] <= vehicles and row["rerouted"] <= comparisons <= limit):
        raise ValueError(f"{where}: invalid queue_max, lookups or rerouted")
    if row["hub_a"] + row["hub_b"] > entities - vehicles or not 0 < row["hottest"] <= entities:
        raise ValueError(f"{where}: invalid pedestrian hubs or hottest bucket")

    # For sorted counts, rank r is P95 and rank n is the maximum. The
    # intervening probes can take any value between those two order statistics.
    n, p95, peak = row["queries"], row["p95_candidates"], row["max_candidates"]
    rank = (95 * n + 99) // 100
    if not (
        n in (32, 320, 3200, 32000) and 0 < p95 <= peak <= entities
        and (n - rank) * p95 + peak <= row["candidates"] <= rank * p95 + (n - rank) * peak
        and 0 < row["hits"] <= row["candidates"]
    ):
        raise ValueError(f"{where}: invalid queries, candidates or hits")

    audit = tick == 1 or tick % 30 == 0
    if (row["visible"] >= 0) != audit or row["visible"] > entities or (row["verify_ns"] > 0) != audit:
        raise ValueError(f"{where}: invalid visible sample or verify_ns")
    if not audit and any(row.get(k) for k in SPARSE):
        raise ValueError(f"{where}: memory sample outside audit cadence")
    if row["hwm_kib"] and row["rss_kib"] > row["hwm_kib"]:
        raise ValueError(f"{where}: rss_kib exceeds hwm_kib")
    elapsed = row["wall_ns"] - (previous["wall_ns"] if previous else 0)
    stages = [row[k] for k in ("traffic_ns", "ecs_ns", "space_ns", "hash_ns")]
    if not all(stages) or not row["gpu_ns"] or sum(stages) > row["sim_ns"]:
        raise ValueError(f"{where}: invalid simulation stage or GPU time")
    if row["frame_ns"] != row["sim_ns"] + row["gpu_ns"] or elapsed < row["frame_ns"] + row["verify_ns"]:
        raise ValueError(f"{where}: inconsistent wall or frame time")


def read_trace(path):
    with open(path, encoding="utf-8", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        header = next(reader, None)
        if header not in (HEADER, EXTENDED):
            raise ValueError(f"{path}: expected 35- or 46-column City CSV header")
        numeric = {k: 128 if k.endswith("_ns") else 64 for k in header if k not in ("state_hash", "phase", "mode")}
        previous = None
        for tick, fields in enumerate(reader, 1):
            where = f"{path}: tick {tick}"
            if len(fields) != len(header):
                raise ValueError(f"{where}: wrong column count")
            row = dict(zip(header, fields))
            for key, bits in numeric.items():
                value = row[key]
                if not (value.isascii() and value.isdecimal()) and not (key == "visible" and value == "-1"):
                    raise ValueError(f"{where}: invalid {key}: {value!r}")
                row[key] = int(value)
                if row[key].bit_length() > bits:
                    raise ValueError(f"{where}: out of range {key}")
            validate(row, tick, previous, where)
            yield row
            previous = row


def latency(samples):
    ordered = sorted(samples)
    n = len(ordered)
    return {
        **{f"p{p}": ordered[(p * n - 1) // 100] / 1e6 for p in (50, 95, 99)},
        "mean": sum(ordered) / n / 1e6,
        "over_20ms": sum(v > 20_000_000 for v in ordered),
    }


def performance(frame, sim, wall_ns):
    n = len(frame)
    return {
        "ticks": n, "wall_s": wall_ns / 1e9,
        "offscreen_wall_steps_per_s": n * 1e9 / wall_ns,
        "sim_steps_per_s": n * 1e9 / sum(sim),
        "frame_ms": latency(frame), "sim_ms": latency(sim),
    }


def seams(values):
    # Exclude the terminal cycle end only from paired observations: it has no +16.
    ends = values[CYCLE - 1::CYCLE]
    pairs = (len(values) - SEAM) // CYCLE
    result = {
        "cycle_ends": len(ends), "nonzero_ends": sum(v > 0 for v in ends),
        "last": ends[-1], "complete_seams": pairs,
    }
    if not pairs:
        return result
    offsets = [values[CYCLE - 1 + i::CYCLE][:pairs] for i in range(SEAM + 1)]
    rises = [max(row) - row[0] for row in zip(*offsets)]
    worst = rises.index(max(rises))
    return {
        **result,
        "mean_at_offsets_0_to_16": [sum(v) / pairs for v in offsets],
        "peak_at_offsets_0_to_16": [max(v) for v in offsets],
        "rebound_seams": sum(rise > 0 for rise in rises),
        "zero_to_positive": sum(base == 0 and rise > 0 for base, rise in zip(offsets[0], rises)),
        "mean_rebound": sum(rises) / pairs, "max_rebound": rises[worst],
        "worst_end_tick": (worst + 1) * CYCLE if rises[worst] else None,
    }


def phase_slice(values, index):
    result = array(values.typecode)
    for start in range(index * 60, len(values), CYCLE):
        result.extend(values[start:start + 60])
    return result


class Run:
    def __init__(self, path):
        self.path = path
        # Keep only compact columns needed for exact ranks, windows and seams.
        self.wall = array("d", [0])
        self.frame = array("d")
        self.sim = array("d")
        self.queues = {k: array("I") for k in ("queued", "queue_max")}
        self.memory = {k: array("Q") for k in MEMORY}
        self.phases = {p: dict.fromkeys(TOTALS + ["wall_ns"], 0) for p in PHASES}
        self.last = None

    def add(self, row):
        totals = self.phases[row["phase"]]
        # Phases recur in disjoint slices, so attribute only the current wall delta.
        totals["wall_ns"] += row["wall_ns"] - (self.last["wall_ns"] if self.last else 0)
        for key in TOTALS:
            totals[key] += row.get(key, 0)
        self.wall.append(row["wall_ns"])
        self.frame.append(row["frame_ns"])
        self.sim.append(row["sim_ns"])
        for key, values in self.queues.items():
            values.append(row[key])
        for key in ("rss_kib", "hwm_kib"):
            self.memory[key].append(row[key])
        if row["tick"] == 1 or row["tick"] % 30 == 0:
            for key in SPARSE:
                self.memory[key].append(row.get(key, 0))
        self.last = row

    def memory_stats(self, key, start, stop, trend=False):
        # Window is (start, stop]. Sparse sample indices 0,1,2,... map to ticks 1,30,60,...
        sparse = key in SPARSE
        lo = start // 30 + int(start > 0) if sparse else start
        hi = stop // 30 + 1 if sparse else stop
        samples = self.memory[key]
        times, values = array("d"), array("Q")
        for i in range(lo, hi):
            if samples[i]:  # Zero means unavailable, not a measurement of zero usage.
                values.append(samples[i])
                if trend:
                    tick = max(1, i * 30) if sparse else i + 1
                    times.append((self.wall[tick] - self.wall[start]) / 3.6e12)
        n = len(values)
        result = {
            "samples": n, "first": values[0] if n else None, "last": values[-1] if n else None,
            "mean": sum(values) / n if n else None, "peak": max(values, default=None),
        }
        if trend:
            result["delta"] = values[-1] - values[0] if n >= 2 else None
            result["slope_per_hour"] = linear_regression(times, values).slope if n >= 3 else None
        return result

    def window(self, start, stop):
        return {
            "first_tick": start + 1, "last_tick": stop,
            **performance(self.frame[start:stop], self.sim[start:stop], self.wall[stop] - self.wall[start]),
            "memory": {k: self.memory_stats(k, start, stop) for k in MEMORY},
            "queue_end": {k: v[stop - 1] for k, v in self.queues.items()},
        }

    def workload(self, totals, n):
        passed = totals["moving"] + totals["arrived"]
        return {
            "passed": passed, "arrived": totals["arrived"],
            "blocked_vehicle_step_ratio": totals["queued"] / (n * self.last["vehicles"]),
            "queries_per_wall_s": totals["queries"] * 1e9 / totals["wall_ns"],
            "mean_ms": {k[:-3]: totals[k] / n / 1e6 if k in self.last else None for k in STAGES},
            "mean_counts": {k: totals[k] / n for k in COUNTS},
        }

    def phase_summary(self, index, totals):
        frame, sim = phase_slice(self.frame, index), phase_slice(self.sim, index)
        end = len(self.frame) - CYCLE + (index + 1) * 60
        return {
            **performance(frame, sim, totals["wall_ns"]),
            **self.workload(totals, len(frame)),
            "queue_end": {k: v[end - 1] for k, v in self.queues.items()},
        }

    def summary(self, soak):
        n = len(self.frame)
        if not n or n % CYCLE:
            raise ValueError(f"{self.path}: expected whole 300-tick cycles, got {n} ticks")
        if soak and self.last["wall_ns"] < 3600 * 10**9:
            raise ValueError(f"{self.path}: --soak requires at least 3600 seconds of wall time")
        width = n // 10
        middle = (n - width) // 2
        totals = {k: sum(p[k] for p in self.phases.values()) for k in TOTALS + ["wall_ns"]}
        return {
            **{k: self.last[k] for k in ("entities", "vehicles", "seed", "mode")},
            "cycles": n // CYCLE, "last_state_hash": self.last["state_hash"],
            "clock_backlog_last": self.last["backlog"],
            "overall": self.window(0, n) | self.workload(totals, n),
            "phases": {p: self.phase_summary(i, self.phases[p]) for i, p in enumerate(PHASES)},
            "windows": {
                "first": self.window(0, width), "middle": self.window(middle, middle + width),
                "last": self.window(n - width, n),
            },
            "second_half": {k: self.memory_stats(k, n // 2, n, trend=True) for k in MEMORY},
            "seams": {k: seams(v) for k, v in self.queues.items()},
        }


def analyze(path, compare=None, soak=False):
    runs = [Run(path)]
    if compare is not None:
        runs.append(Run(compare))
    for tick, rows in enumerate(zip_longest(*(read_trace(run.path) for run in runs)), 1):
        if None in rows:
            raise ValueError(f"tick {tick}: trace lengths differ")
        if len(rows) == 2:
            for key in REPLAY:
                if rows[0][key] != rows[1][key]:
                    raise ValueError(f"tick {tick}: {key}: {rows[0][key]} != {rows[1][key]}")
        for run, row in zip(runs, rows):
            run.add(row)
    report = runs[0].summary(soak)
    if len(runs) == 2:
        report.update(matched_ticks=len(runs[0].frame), compare=runs[1].summary(soak))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", metavar="TRACE")
    parser.add_argument("--compare", metavar="OTHER", help="check deterministic columns at every tick")
    parser.add_argument("--soak", action="store_true", help="require at least 3600 wall seconds per trace")
    args = parser.parse_args()
    try:
        print(json.dumps(analyze(args.trace, args.compare, args.soak), allow_nan=False))
    except (OSError, csv.Error, ValueError) as error:
        print(json.dumps({"error": str(error)}))
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
