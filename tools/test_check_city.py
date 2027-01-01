"""Synthetic City v1 contract tests. Run with python3 -B tools/test_check_city.py."""

import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from check_city import HEADER, PHASES, analyze


def sample(tick):
    audit = tick == 1 or tick % 30 == 0
    rebuild = tick % 30 == 1
    traffic = 50 if rebuild else 10
    return dict(
        tick=tick, phase=PHASES[(tick - 1) // 60 % 5], seed=0x13579BDF, mode="baseline",
        entities=4096, vehicles=410, queued=41, moving=365, arrived=4, backlog=0,
        state_hash=f"{tick:016x}", queue_max=8, trees=4 if rebuild else 0,
        lookups=369, rerouted=0, queries=32, candidates=300, hits=180, hottest=12,
        p95_candidates=16, max_candidates=22, hub_a=10, hub_b=5,
        wall_ns=200 * tick, frame_ns=traffic + 90, sim_ns=traffic + 40, gpu_ns=50,
        traffic_ns=traffic, ecs_ns=10, space_ns=15, hash_ns=10,
        verify_ns=20 if audit else 0, visible=0 if audit else -1, rss_kib=500, hwm_kib=600,
    )


class CityTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def trace(self, name="a", ticks=300, changes=None, **defaults):
        path = self.root / name
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, HEADER)
            writer.writeheader()
            for tick in range(1, ticks + 1):
                writer.writerow(sample(tick) | defaults | (changes or {}).get(tick, {}))
        return path

    def test_totals_and_timing(self):
        report = analyze(self.trace(ticks=600), None)
        for stats, ticks in [(report["overall"], 600), (report["phases"]["normal"], 120),
                             (report["cycles"][1], 300)]:
            self.assertEqual(stats["passed"], 369 * ticks)
            self.assertEqual(stats["arrived"], 4 * ticks)
            self.assertEqual(stats["blocked_vehicle_step_ratio"], 0.1)
            self.assertEqual(stats["wall_s"], ticks * 200 / 1e9)
            groups = stats["by_step"]
            self.assertEqual(groups["rebuild"]["ticks"], ticks // 30)
            self.assertEqual(groups["rebuild"]["traffic_ms"]["p95"], 50 / 1e6)
            self.assertEqual(groups["other"]["sim_ms"]["p99"], 50 / 1e6)
        self.assertEqual(report["overall"]["visible"]["samples"], 21)
        self.assertIsNone(report["rss_trend_kib_per_cycle"])

    def test_missing_memory_is_not_flat(self):
        flat = self.trace(ticks=1200)
        absent = self.trace("b", 1200, rss_kib=0, hwm_kib=0, mode="indexed")
        report = analyze(flat, None)
        self.assertEqual(report["rss_trend_kib_per_cycle"], 0)
        missing = analyze(absent, None)
        self.assertIsNone(missing["rss_trend_kib_per_cycle"])
        self.assertEqual(missing["overall"]["rss_samples"], 0)
        for key in ("rss_mean_kib", "rss_end_kib", "rss_peak_kib", "hwm_peak_kib"):
            self.assertIsNone(missing["overall"][key])
        gap = analyze(self.trace(ticks=1200, changes={600: {"rss_kib": 0}}), None)
        self.assertEqual(gap["overall"]["rss_mean_kib"], 500)
        self.assertIsNone(gap["rss_trend_kib_per_cycle"])

    def test_replay_checks_each_tick_not_mode_time_or_memory(self):
        a = self.trace()
        b = self.trace("b", mode="parallel", rss_kib=450, changes={2: {"gpu_ns": 51, "frame_ns": 101}})
        self.assertEqual(analyze(a, b)["matched_ticks"], 300)
        for tick, changes in [(181, {"state_hash": "f" * 16}), (30, {"visible": 1}), (2, {"hits": 181})]:
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, f"tick {tick}: {next(iter(changes))}"):
                analyze(a, self.trace("b", changes={tick: changes}))
        with self.assertRaisesRegex(ValueError, "lengths differ"):
            analyze(a, self.trace("b", 299))
        with self.assertRaisesRegex(ValueError, "whole 300-tick"):
            analyze(self.trace(ticks=299), None)

    def test_invalid_frames(self):
        for tick, changes in [
            (1, {"visible": -1}), (30, {"verify_ns": 0}), (30, {"visible": 4097}),
            (2, {"visible": 0}), (2, {"verify_ns": 1}), (1, {"wall_ns": 159}),
            (2, {"wall_ns": 299}), (2, {"wall_ns": 200}), (2, {"frame_ns": 101}),
            (2, {"traffic_ns": 16}), (2, {"gpu_ns": 0, "frame_ns": 50}),
            *((2, {k: 0}) for k in ("traffic_ns", "ecs_ns", "space_ns", "hash_ns")),
            (2, {"mode": "parallel"}), (2, {"phase": "recovery"}), (2, {"tick": 1}),
            (2, {"backlog": 1}), (2, {"moving": 366}), (2, {"queue_max": 411}),
            (2, {"lookups": 368}), (31, {"rerouted": 1}), (31, {"trees": 0}), (2, {"trees": 4}),
            (2, {"queries": 31}), (2, {"hits": 301}), (2, {"p95_candidates": 23}),
            (2, {"candidates": 519}), (2, {"max_candidates": 4097}), (2, {"hottest": 4097}),
            (2, {"hub_a": 3682}), (2, {"rss_kib": 601}), (2, {"hwm_kib": 2**64}),
        ]:
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, f"tick {tick}:"):
                analyze(self.trace(changes={tick: changes}), None)


if __name__ == "__main__":
    unittest.main()
