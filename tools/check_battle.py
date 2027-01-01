#!/usr/bin/env python3
"""Audit 700 raw steps. Never discard stalled ticks or the end of the battle."""
import argparse
import csv
import json
from statistics import mean
from itertools import groupby

WARM = 100
TICKS = 700
BUDGET = 20_000_000
COST = "path_ns move_ns fog_ns target_ns weapons_ns damage_ns hash_ns".split()
STAGES = "path formation avoidance targeting aim cooldown projectile damage fog moved shots hits deaths respawns".split()


def require(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    with open(path, encoding="utf-8", newline="") as stream:
        return [{k: v if k in ("mode", "scenario", "state_hash") else int(v)
                 for k, v in row.items()} for row in csv.DictReader(stream)]


def percentile(values, p):
    return sorted(values)[(len(values) * p - 1) // 100]


def times(ns):
    return {
        **{f"p{p}_ms": percentile(ns, p) / 1e6 for p in [50, 95, 99]},
        "steps_per_s": len(ns) * 1e9 / sum(ns),
        "over_budget": sum(t > BUDGET for t in ns),
        "worst_streak": max((len(list(g)) for k, g in groupby(t > BUDGET for t in ns) if k), default=0),
    }


def summarize(rows):
    require(len(rows) == TICKS, "trace must have exactly 700 rows")
    first = rows[0]
    side, mode, scene = first["side"], first["mode"], first["scenario"]
    require(mode in ("sim", "gpu") and scene in ("dense", "dispersed"), "bad profile")
    require(16 <= side <= 25000, "invalid side count")
    alive = {"a": side, "b": side}
    prev = None
    for tick, row in enumerate(rows, 1):
        def check(ok, reason):
            require(ok, f"step {tick}: {reason}")

        check(row["tick"] == tick and row["seed"] == 0x52545331, "bad clock/seed")
        check(all(row[k] == first[k] for k in ("side", "mode", "scenario")), "changed workload")
        check(all(v >= 0 for k, v in row.items() if isinstance(v, int) and k != "visible"), "negative field")
        for team in ("a", "b"):
            before = alive[team] + row["respawns_" + team]
            alive[team] = row["alive_" + team]
            check(row["engaged_" + team] <= before <= side, "excess engagement or population")
            check(before == alive[team] + row["deaths_" + team], "lost or duplicated slot")
            due = rows[tick - 9]["deaths_" + team] if tick > 8 else 0
            check(row["respawns_" + team] == due, "respawn deadline")
        for event in ("deaths", "respawns"):
            check(row[event] == row[event + "_a"] + row[event + "_b"], "team split")
        live = sum(alive.values()) + row["deaths"]
        check(all(row[k] == live for k in ("formation", "fog", "targeting", "aim", "cooldown")), "AI coverage")
        check(row["path"] == ((32 if scene == "dispersed" else 2) if tick % 30 == 0 else 0), "route refresh")
        check(row["shots"] <= row["engaged_a"] + row["engaged_b"], "extra shots")
        check(row["deaths"] <= row["damage"] <= row["hits"] <= row["projectile"], "invalid hit chain")
        check(row["moved"] <= live and row["avoidance"] <= 12 * live, "steering counts")
        if prev:
            check(prev["shots"] <= row["projectile"] <= prev["projectile"] + prev["shots"] - prev["hits"],
                  "projectile conservation")
        else:
            check(row["projectile"] == 0, "preloaded shots")
        check(sum(row[k] for k in COST) <= row["sim_ns"], "timing overlap")
        check(row["frame_ns"] == row["sim_ns"] + row["gpu_ns"] and row["sim_ns"] > 0, "frame accounting")
        check(row["wall_ns"] >= row["frame_ns"] + (prev["wall_ns"] if prev else 0), "invalid wall time")
        check((mode == "gpu") == (row["gpu_ns"] > 0), "invalid rendering mode")
        sampled = mode == "gpu" and (tick == 1 or tick % 100 == 0)
        check(0 <= row["visible"] <= sum(alive.values()) if sampled else row["visible"] == -1, "draw audit")
        prev = row

    measured = rows[WARM:]
    elapsed = rows[-1]["wall_ns"] - rows[WARM - 1]["wall_ns"]
    summary = {"scene": scene, "side": side, "mode": mode, "ticks": len(measured), "wall_s": elapsed / 1e9,
               "wall_hz": len(measured) * 1e9 / elapsed,
               "sim": times([r["sim_ns"] for r in measured]), "frame": times([r["frame_ns"] for r in measured]),
               "events": {k: sum(r[k] for r in measured) for k in STAGES},
               "mean_ms": {k: mean(r[k] for r in measured) / 1e6 for k in COST + ["gpu_ns"]}}
    for team in ("a", "b", "both"):
        counts = [r["engaged_a"] + r["engaged_b"] if team == "both" else r["engaged_" + team] for r in measured]
        summary[team] = {"min": min(counts), "p10": percentile(counts, 10), "p50": percentile(counts, 50),
                         "peak": max(counts), "empty": counts.count(0),
                         "worst_50_mean": min(sum(counts[i:i + 50]) for i in range(len(counts) - 49)) / 50}
    summary["sustained"] = (all(summary["events"].values()) and not summary["a"]["empty"]
                             and not summary["b"]["empty"] and len({r["state_hash"] for r in measured}) > 1)
    summary["pass_50"] = (summary["sustained"] and summary["wall_hz"] >= 50
                          and summary["frame"]["p99_ms"] <= 20)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    parser.add_argument("--compare")
    args = parser.parse_args()
    rows = read(args.csv)
    report = summarize(rows)
    if args.compare:
        other = read(args.compare)
        report["compare"] = summarize(other)
        for a, b in zip(rows, other, strict=True):
            for k in a:
                if k not in ("mode", "visible") and not k.endswith("_ns"):
                    require(a[k] == b[k], f"diverged at tick {a['tick']}: {k}")
        report["matched_ticks"] = len(rows)
    print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    main()
