"""Reject misleading throughput claims and find mid-run divergence."""
import unittest

from check_battle import summarize


def trace():
    for tick in range(1, 701):
        yield dict(tick=tick, seed=0x52545331, side=16, scenario="dense", mode="sim",
                   alive_a=16, alive_b=16, engaged_a=16, engaged_b=16,
                   shots=1, hits=int(tick > 1), deaths=0, deaths_a=0, deaths_b=0,
                   respawns=0, respawns_a=0, respawns_b=0, sim_ns=10_000_000,
                   frame_ns=10_000_000, gpu_ns=0, wall_ns=tick*51_000_000,
                   path=int(tick % 30 == 0)*2, formation=32, avoidance=32,
                   targeting=32, aim=32, cooldown=32, projectile=int(tick > 1),
                   damage=int(tick > 1), fog=32, moved=32, path_ns=1, move_ns=1,
                   fog_ns=1, target_ns=1, weapons_ns=1, damage_ns=1, hash_ns=1,
                   state_hash=f"{tick:016x}", visible=-1)


class RejectionTests(unittest.TestCase):
    def test_duplicate_shooter(self):
        rows = list(trace())
        rows[180]["engaged_a"] += 1
        with self.assertRaisesRegex(ValueError, "step 181"):
            summarize(rows)

    def test_missing_and_empty(self):
        rows = list(trace())
        with self.assertRaisesRegex(ValueError, "700"):
            summarize(rows[:-1])
        rows[120]["engaged_a"] = 0
        result = summarize(rows)
        self.assertEqual(result["a"]["empty"], 1)
        self.assertFalse(result["pass_50"])

    def test_mean_alone_does_not_clear_the_gate(self):
        rows = list(trace())
        for row in rows[-7:]:
            row["sim_ns"] = row["frame_ns"] = 50_000_000
        result = summarize(rows)
        self.assertEqual(result["frame"]["worst_streak"], 7)
        self.assertGreater(result["frame"]["steps_per_s"], 50)
        self.assertEqual(result["frame"]["p99_ms"], 50)
        self.assertFalse(result["pass_50"])

    def test_no_deaths_is_not_a_sustained_battle(self):
        rows = list(trace())
        for row in rows:
            row["wall_ns"] = row["tick"] * 11_000_000
        self.assertFalse(summarize(rows)["sustained"])


if __name__ == "__main__":
    unittest.main()
