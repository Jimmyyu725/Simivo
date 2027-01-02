#!/usr/bin/env python3
"""Comprehensive unit tests (positive + adversarial negative fixtures) for Simivo R8 V01 auditors.

Pure Python 3 stdlib `unittest`. Never invokes `cargo` and never mutates the repository.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import audit_bevy_isolation as bevy_audit
import audit_rigid_trajectory as rigid_audit


def _write(path: Path, content: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")
    return path


def _make_csv_rows(rows: list[dict[str, object]], columns: list[str]) -> str:
    lines = [",".join(columns)]
    for row in rows:
        lines.append(",".join(str(row[c]) for c in columns))
    return "\n".join(lines) + "\n"


def _make_clean_mini_engine(root: Path) -> Path:
    """Create a minimal clean synthetic Simivo engine repo passing every R8 audit rule."""
    # Root Cargo.toml
    _write(
        root / "Cargo.toml",
        """\
[workspace]
resolver = "3"
members = ["crates/*"]
exclude = ["vendor/bevy"]

[workspace.dependencies]
bevy_app = { path = "vendor/bevy/crates/bevy_app" }
bevy_asset = { path = "vendor/bevy/crates/bevy_asset" }
bevy_ecs = { path = "vendor/bevy/crates/bevy_ecs" }
bevy_render = { path = "vendor/bevy/crates/bevy_render" }
wgpu = "31"

[package]
name = "simivo"
version = "0.1.0"
edition = "2024"

[features]
default = ["bevy"]
bevy = ["dep:simivo-bevy"]
gpu = ["dep:simivo-gpu"]
render = ["bevy", "gpu", "simivo-bevy/render"]

[dependencies]
simivo-core = { path = "crates/core" }
simivo-physics = { path = "crates/physics" }
simivo-rigidbody = { path = "crates/rigidbody" }
simivo-bevy = { path = "crates/bevy", optional = true }
simivo-gpu = { path = "crates/gpu", optional = true }
""",
    )
    _write(root / "src" / "lib.rs", "pub use simivo_core as core;\npub use simivo_physics as physics;\n")
    _write(root / "BEVY.md", "# Embedded Bevy in Simivo\n")
    _write(root / "AGENTS.md", "Simivo must stay independent of Rusted Warfare.\n")

    # Core + physics + R8 rigidbody + bevy + gpu + scenes crates
    _write(
        root / "crates" / "core" / "Cargo.toml",
        '[package]\nname = "simivo-core"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(root / "crates" / "core" / "src" / "lib.rs", "pub struct Clock { pub tick: u64 }\n")

    _write(
        root / "crates" / "physics" / "Cargo.toml",
        '[package]\nname = "simivo-physics"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(root / "crates" / "physics" / "src" / "lib.rs", "pub struct Shape2d { pub radius: f64 }\n")

    _write(
        root / "crates" / "rigidbody" / "Cargo.toml",
        """\
[package]
name = "simivo-rigidbody"
version = "0.1.0"
edition = "2024"

[dependencies]
simivo-physics = { path = "../physics" }
""",
    )
    _write(
        root / "crates" / "rigidbody" / "src" / "lib.rs",
        "pub struct RigidWorld;\nimpl RigidWorld { pub fn step(&mut self, _dt_ms: u32) {} }\n",
    )

    _write(
        root / "crates" / "scene" / "Cargo.toml",
        '[package]\nname = "simivo-scene"\nversion = "0.1.0"\nedition = "2024"\n[dependencies]\nserde = "1"\n',
    )
    _write(root / "crates" / "scene" / "src" / "lib.rs", "pub struct SceneManager;\n")

    _write(
        root / "crates" / "save" / "Cargo.toml",
        '[package]\nname = "simivo-save"\nversion = "0.1.0"\nedition = "2024"\n[dependencies]\nserde = "1"\nserde_json = "1"\n',
    )
    _write(root / "crates" / "save" / "src" / "lib.rs", 'pub const MAGIC: &[u8] = b"SIMIVO-SAVE/0001";\n')

    _write(
        root / "crates" / "media" / "Cargo.toml",
        '[package]\nname = "simivo-media"\nversion = "0.1.0"\nedition = "2024"\n[dependencies]\nserde = "1"\n',
    )
    _write(root / "crates" / "media" / "src" / "lib.rs", "pub struct MediaTimeline;\n")

    _write(
        root / "crates" / "bevy" / "Cargo.toml",
        """\
[package]
name = "simivo-bevy"
version = "0.1.0"
edition = "2024"

[features]
default = []
render = ["dep:bevy_render", "dep:simivo-gpu", "dep:wgpu"]

[dependencies]
bevy_app.workspace = true
bevy_asset.workspace = true
bevy_ecs.workspace = true
bevy_render = { workspace = true, optional = true }
simivo-gpu = { path = "../gpu", optional = true }
wgpu = { workspace = true, optional = true }
""",
    )
    _write(root / "crates" / "bevy" / "src" / "lib.rs", "pub struct Adapter;\n")

    _write(
        root / "crates" / "gpu" / "Cargo.toml",
        """\
[package]
name = "simivo-gpu"
version = "0.1.0"
edition = "2024"

[dependencies]
wgpu.workspace = true
""",
    )
    _write(root / "crates" / "gpu" / "src" / "lib.rs", "pub struct GpuHost;\n")

    # Embedded vendor/bevy tree with all required crates and license files
    vendor = root / "vendor" / "bevy"
    _write(
        vendor / "Cargo.toml",
        """\
[package]
name = "bevy"
version = "0.20.0-dev"
edition = "2024"

[workspace]
members = ["crates/*"]

[dependencies]
bevy_internal = { path = "crates/bevy_internal", version = "0.20.0-dev" }
""",
    )
    for crate_name in (
        "bevy_internal",
        "bevy_ecs",
        "bevy_app",
        "bevy_asset",
        "bevy_state",
        "bevy_scene",
        "bevy_world_serialization",
        "bevy_reflect",
        "bevy_winit",
        "bevy_render",
    ):
        _write(
            vendor / "crates" / crate_name / "Cargo.toml",
            f'[package]\nname = "{crate_name}"\nversion = "0.20.0-dev"\nedition = "2024"\n',
        )
        _write(vendor / "crates" / crate_name / "src" / "lib.rs", f"// {crate_name}\n")

    _write(
        vendor / "third_party" / "bevy_mikktspace" / "Cargo.toml",
        '[package]\nname = "bevy_mikktspace"\nversion = "1.0.0"\nedition = "2024"\n',
    )
    _write(vendor / "third_party" / "bevy_mikktspace" / "README.md", "Zlib license agreement for mikktspace.\n")
    _write(vendor / "LICENSE-MIT", "MIT License\n")
    _write(vendor / "LICENSE-APACHE", "Apache License 2.0\n")
    _write(vendor / "CREDITS.md", "Bevy Contributors\n")
    _write(vendor / "THIRD_PARTY_NOTICES.txt", "Third-party notices\n")

    # Clean Cargo.lock with single-version local Bevy packages
    _write(
        root / "Cargo.lock",
        """\
version = 4

[[package]]
name = "simivo"
version = "0.1.0"
dependencies = [
 "simivo-bevy",
 "simivo-core",
 "simivo-physics",
 "simivo-rigidbody",
]

[[package]]
name = "simivo-core"
version = "0.1.0"

[[package]]
name = "simivo-physics"
version = "0.1.0"

[[package]]
name = "simivo-rigidbody"
version = "0.1.0"

[[package]]
name = "simivo-bevy"
version = "0.1.0"
dependencies = [
 "bevy_app",
 "bevy_asset",
 "bevy_ecs",
]

[[package]]
name = "bevy_app"
version = "0.20.0-dev"

[[package]]
name = "bevy_asset"
version = "0.20.0-dev"

[[package]]
name = "bevy_ecs"
version = "0.20.0-dev"
""",
    )
    return root


class TestRigidTrajectoryAuditor(unittest.TestCase):
    COLUMNS = [
        "step",
        "body_id",
        "x",
        "y",
        "rot",
        "vx",
        "vy",
        "ang_vel",
        "sleeping",
        "contacts",
        "event_count",
        "total_energy",
        "digest",
    ]

    def _base_rows(self, steps: range = range(0, 6)) -> list[dict[str, object]]:
        rows: list[dict[str, object]] = []
        for s in steps:
            for bid in (1, 2):
                rows.append({
                    "step": s,
                    "body_id": bid,
                    "x": round(1.0 + 0.1 * s + 0.5 * bid, 6),
                    "y": round(2.0 - 0.05 * s, 6),
                    "rot": round(0.01 * s * bid, 6),
                    "vx": 0.5 if bid == 1 else -0.5,
                    "vy": 0.0,
                    "ang_vel": 0.02 * bid,
                    "sleeping": "false" if s < 4 else "true",
                    "contacts": 1 if s >= 2 else 0,
                    "event_count": 1 if s == 2 else 0,
                    "total_energy": round(10.0 - 0.1 * s, 6),
                    "digest": f"deadbeef{s:04d}{bid:04d}",
                })
        return rows

    def test_exact_csv_clean_pass_with_canonical_signed_zero_and_distinct_pid(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows()
            rows_b = [dict(r) for r in rows_a]
            rows_b[0]["vy"] = "-0.0"  # Canonicalized to +0.0 by default
            pa = _write(d / "run_a.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "run_b.csv", _make_csv_rows(rows_b, self.COLUMNS))
            ma = _write(d / "meta_a.json", json.dumps({"pid": 1001}))
            mb = _write(d / "meta_b.json", json.dumps({"pid": 2002}))

            rep = rigid_audit.compare_rigid_trajectories(
                pa,
                pb,
                mode="exact",
                meta_a=ma,
                meta_b=mb,
                require_distinct_process=True,
                check_energy="damped",
            )
            self.assertTrue(rep["ok"], rep)
            self.assertIsNone(rep["first_divergence"])
            self.assertEqual(rep["rows_compared"], 12)
            self.assertTrue(rep["energy_check"]["ok"])

            # Enabling --strict-signed-zero MUST reject +0.0 vs -0.0.
            rep_strict = rigid_audit.compare_rigid_trajectories(
                pa,
                pb,
                mode="exact",
                strict_signed_zero=True,
            )
            self.assertFalse(rep_strict["ok"])
            self.assertEqual(rep_strict["first_divergence"]["field"], "vy")
            self.assertEqual(rep_strict["first_divergence"]["reason"], "signed_zero_mismatch")

    def test_exact_mid_run_snapshot_suffix_jsonl_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            lines_a = [json.dumps({"meta": {"pid": 3001, "scenario": "stack"}})]
            lines_b = [json.dumps({"meta": {"pid": 4002, "scenario": "stack"}})]
            for s in range(0, 11):
                rec = {
                    "step": s,
                    "body_id": 7,
                    "pos": [1.0 + 0.1 * s, 2.0],
                    "rot": 0.25,
                    "vel": [0.1, 0.0],
                    "ang_vel": 0.0,
                    "sleeping": False,
                    "contacts": 1,
                    "event_count": 0,
                    "energy": 5.0,
                    "digest": f"abc{s:04d}",
                }
                lines_a.append(json.dumps(rec))
                if s >= 5:
                    lines_b.append(json.dumps(rec))
            pa = _write(d / "cont.jsonl", "\n".join(lines_a) + "\n")
            pb = _write(d / "restored.jsonl", "\n".join(lines_b) + "\n")

            rep = rigid_audit.compare_rigid_trajectories(
                pa,
                pb,
                mode="exact",
                start_step=5,
                require_distinct_process=True,
                check_energy="elastic",
            )
            self.assertTrue(rep["ok"], rep)
            self.assertEqual(rep["rows_compared"], 6)
            self.assertEqual(rep["step_range_a"], [0, 10])
            self.assertEqual(rep["step_range_b"], [5, 10])

    def test_cross_arch_within_tolerances_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows()
            rows_b = [dict(r) for r in rows_a]
            # Perturb floats strictly within default cross-arch tolerances
            rows_b[4]["x"] = float(rows_b[4]["x"]) + 5e-7          # <= 1e-6
            rows_b[4]["rot"] = float(rows_b[4]["rot"]) - 8e-7      # <= 1e-6
            rows_b[4]["vx"] = float(rows_b[4]["vx"]) + 9e-6        # <= 1e-5
            rows_b[4]["ang_vel"] = float(rows_b[4]["ang_vel"]) - 5e-6  # <= 1e-5
            rows_b[4]["total_energy"] = float(rows_b[4]["total_energy"]) * (1.0 + 5e-5)  # rel <= 1e-4
            rows_b[4]["digest"] = "different_bitwise_hash_on_x86"
            pa = _write(d / "mac.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "nas.csv", _make_csv_rows(rows_b, self.COLUMNS))

            rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="cross-arch")
            self.assertTrue(rep["ok"], rep)
            self.assertEqual(rep["digest_mismatches_info"], 1)
            self.assertIsNone(rep["first_divergence"])

    def test_negative_exact_tiny_float_drift_1e9_fails(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows()
            rows_b = [dict(r) for r in rows_a]
            rows_b[5]["x"] = f"{float(rows_b[5]['x']) + 1e-9:.12f}"
            pa = _write(d / "a.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "b.csv", _make_csv_rows(rows_b, self.COLUMNS))

            rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="exact")
            self.assertFalse(rep["ok"])
            fd = rep["first_divergence"]
            self.assertIsNotNone(fd)
            self.assertEqual(fd["row_index"], 5)
            self.assertEqual(fd["step"], 2)
            self.assertEqual(fd["body_id"], 2)
            self.assertEqual(fd["field"], "x")
            self.assertEqual(fd["tolerance"], 0.0)
            self.assertAlmostEqual(fd["abs_diff"], 1e-9, places=12)
            self.assertIn("raw_line_a", fd)
            self.assertIn("raw_line_b", fd)
            self.assertIsNotNone(fd["rel_diff"])

    def test_negative_cross_arch_middle_step_float_breach_identical_final_step(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows(range(0, 6))
            rows_b = [dict(r) for r in rows_a]
            # Middle step (step=2, body_id=1 -> row_index=4) breaches pos tolerance 2e-6 > 1e-6;
            # final step (step=5) remains 100% identical!
            rows_b[4]["x"] = f"{float(rows_b[4]['x']) + 2e-6:.9f}"
            pa = _write(d / "mac.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "nas.csv", _make_csv_rows(rows_b, self.COLUMNS))

            rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="cross-arch")
            self.assertFalse(rep["ok"])
            fd = rep["first_divergence"]
            self.assertEqual(fd["row_index"], 4)
            self.assertEqual(fd["step"], 2)
            self.assertEqual(fd["body_id"], 1)
            self.assertEqual(fd["field"], "x")
            self.assertEqual(fd["tolerance"], 1e-6)
            self.assertGreater(fd["abs_diff"], 1e-6)
            self.assertEqual(fd["reason"], "cross_arch_float_tolerance_exceeded")

    def test_negative_cross_arch_vel_angvel_energy_breaches(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            for field, delta, expected_reason in (
                ("vx", 2e-5, "cross_arch_float_tolerance_exceeded"),
                ("ang_vel", 2e-5, "cross_arch_float_tolerance_exceeded"),
                ("total_energy", 0.01, "cross_arch_energy_tolerance_exceeded"),
            ):
                rows_a = self._base_rows(range(0, 3))
                rows_b = [dict(r) for r in rows_a]
                rows_b[2][field] = f"{float(rows_b[2][field]) + delta:.9f}"
                pa = _write(d / f"a_{field}.csv", _make_csv_rows(rows_a, self.COLUMNS))
                pb = _write(d / f"b_{field}.csv", _make_csv_rows(rows_b, self.COLUMNS))
                rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="cross-arch")
                self.assertFalse(rep["ok"], f"Expected failure for {field}")
                self.assertEqual(rep["first_divergence"]["field"], field)
                self.assertEqual(rep["first_divergence"]["reason"], expected_reason)

    def test_negative_cross_arch_integer_contacts_and_bool_sleeping_zero_tol(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            for field, bad_val in (("contacts", 2), ("sleeping", "true"), ("event_count", 3)):
                rows_a = self._base_rows(range(0, 4))
                rows_b = [dict(r) for r in rows_a]
                rows_b[2][field] = bad_val
                pa = _write(d / f"a_{field}.csv", _make_csv_rows(rows_a, self.COLUMNS))
                pb = _write(d / f"b_{field}.csv", _make_csv_rows(rows_b, self.COLUMNS))
                rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="cross-arch")
                self.assertFalse(rep["ok"], f"Zero-tol field {field} must fail in cross-arch mode")
                fd = rep["first_divergence"]
                self.assertEqual(fd["field"], field)
                self.assertEqual(fd["step"], 1)
                self.assertEqual(fd["tolerance"], 0)

    def test_negative_nan_and_inf_injection_rejected_even_when_identical(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            for token in ("NaN", "Inf", "-inf"):
                rows_a = self._base_rows(range(0, 3))
                rows_b = [dict(r) for r in rows_a]
                rows_a[3]["y"] = token
                rows_b[3]["y"] = token  # Even identical NaN/Inf on both sides MUST fail!
                pa = _write(d / f"a_{token}.csv", _make_csv_rows(rows_a, self.COLUMNS))
                pb = _write(d / f"b_{token}.csv", _make_csv_rows(rows_b, self.COLUMNS))
                for mode in ("exact", "cross-arch"):
                    rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode=mode)
                    self.assertFalse(rep["ok"], f"{token} must fail in {mode}")
                    rules = {v["rule"] for v in rep["violations"]}
                    self.assertIn("non_finite_value", rules)
                    self.assertEqual(rep["first_divergence"]["field"], "y")

            # JSONL NaN injection
            pa_j = _write(d / "nan_a.jsonl", '{"step":0,"body_id":1,"x":1.0}\n{"step":1,"body_id":1,"x":NaN}\n')
            pb_j = _write(d / "nan_b.jsonl", '{"step":0,"body_id":1,"x":1.0}\n{"step":1,"body_id":1,"x":NaN}\n')
            rep_j = rigid_audit.compare_rigid_trajectories(pa_j, pb_j, mode="cross-arch")
            self.assertFalse(rep_j["ok"])
            self.assertIn("non_finite_value", {v["rule"] for v in rep_j["violations"]})

    def test_negative_truncated_suffix_and_length_mismatch(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows(range(0, 6))
            # Snapshot suffix truncated early (steps 3..4 instead of 3..5)
            rows_b = [r for r in rows_a if 3 <= int(r["step"]) <= 4]
            pa = _write(d / "cont.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "trunc.csv", _make_csv_rows(rows_b, self.COLUMNS))

            rep = rigid_audit.compare_rigid_trajectories(pa, pb, mode="exact", start_step=3)
            self.assertFalse(rep["ok"])
            rules = {v["rule"] for v in rep["violations"]}
            self.assertIn("end_step_mismatch", rules)
            self.assertIn("truncated_tail", rules)
            self.assertEqual(rep["first_divergence"]["step"], 5)

            # Empty overlap when start_step exceeds trace end
            rep_empty = rigid_audit.compare_rigid_trajectories(pa, pb, mode="exact", start_step=99)
            self.assertFalse(rep_empty["ok"])
            self.assertIn("empty_overlap", {v["rule"] for v in rep_empty["violations"]})

            # Missing start_step in B (B starts at 4 instead of 3)
            rows_b_late = [r for r in rows_a if int(r["step"]) >= 4]
            pb_late = _write(d / "late.csv", _make_csv_rows(rows_b_late, self.COLUMNS))
            rep_late = rigid_audit.compare_rigid_trajectories(pa, pb_late, mode="exact", start_step=3)
            self.assertFalse(rep_late["ok"])
            self.assertIn("start_step_missing", {v["rule"] for v in rep_late["violations"]})

            # Full-trace length mismatch without --start-step
            pb_short = _write(d / "short.csv", _make_csv_rows(rows_a[:-1], self.COLUMNS))
            rep_len = rigid_audit.compare_rigid_trajectories(pa, pb_short, mode="exact")
            self.assertFalse(rep_len["ok"])
            self.assertIn("length_mismatch", {v["rule"] for v in rep_len["violations"]})

    def test_negative_identical_pid_and_identical_file_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows = self._base_rows(range(0, 3))
            pa = _write(d / "a.csv", _make_csv_rows(rows, self.COLUMNS))
            pb = _write(d / "b.csv", _make_csv_rows(rows, self.COLUMNS))
            ma = _write(d / "ma.json", json.dumps({"pid": 5555}))
            mb = _write(d / "mb.json", json.dumps({"pid": 5555}))

            rep_pid = rigid_audit.compare_rigid_trajectories(
                pa, pb, mode="exact", meta_a=ma, meta_b=mb, require_distinct_process=True
            )
            self.assertFalse(rep_pid["ok"])
            self.assertIn("same_process_pid", {v["rule"] for v in rep_pid["violations"]})

            # Missing PID when --require-distinct-process is set
            rep_missing = rigid_audit.compare_rigid_trajectories(
                pa, pb, mode="exact", require_distinct_process=True
            )
            self.assertFalse(rep_missing["ok"])
            self.assertIn("missing_process_pid", {v["rule"] for v in rep_missing["violations"]})

            # Identical file path rejected even if allow_same_file=True when require_distinct_process=True
            mb_diff = _write(d / "mb2.json", json.dumps({"pid": 6666}))
            rep_same_file = rigid_audit.compare_rigid_trajectories(
                pa, pa, mode="exact", meta_a=ma, meta_b=mb_diff, require_distinct_process=True, allow_same_file=True
            )
            self.assertFalse(rep_same_file["ok"])
            self.assertIn("same_trace_file", {v["rule"] for v in rep_same_file["violations"]})

    def test_negative_energy_breaches_elastic_and_damped(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            # Elastic energy drifting upward by 2%
            rows_el = self._base_rows(range(0, 4))
            for r in rows_el:
                r["total_energy"] = 10.0 if int(r["step"]) < 3 else 10.2
            pa = _write(d / "el_a.csv", _make_csv_rows(rows_el, self.COLUMNS))
            pb = _write(d / "el_b.csv", _make_csv_rows(rows_el, self.COLUMNS))
            rep_el = rigid_audit.compare_rigid_trajectories(pa, pb, mode="exact", check_energy="elastic")
            self.assertFalse(rep_el["ok"])
            self.assertIn("energy_conservation_breach", {v["rule"] for v in rep_el["violations"]})

            # Damped/restitution=0 run gaining energy on step 2
            rows_dm = self._base_rows(range(0, 4))
            energies = {0: 10.0, 1: 8.0, 2: 8.5, 3: 7.0}
            for r in rows_dm:
                r["total_energy"] = energies[int(r["step"])]
            pa2 = _write(d / "dm_a.csv", _make_csv_rows(rows_dm, self.COLUMNS))
            pb2 = _write(d / "dm_b.csv", _make_csv_rows(rows_dm, self.COLUMNS))
            rep_dm = rigid_audit.compare_rigid_trajectories(pa2, pb2, mode="exact", check_energy="damped")
            self.assertFalse(rep_dm["ok"])
            self.assertIn("energy_damped_increase", {v["rule"] for v in rep_dm["violations"]})

    def test_cli_exit_codes_and_json_output(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            rows_a = self._base_rows(range(0, 3))
            rows_b = [dict(r) for r in rows_a]
            pa = _write(d / "a.csv", _make_csv_rows(rows_a, self.COLUMNS))
            pb = _write(d / "b.csv", _make_csv_rows(rows_b, self.COLUMNS))
            p_ok = subprocess.run(
                [sys.executable, "-B", str(THIS_DIR / "audit_rigid_trajectory.py"), "--trace-a", str(pa), "--trace-b", str(pb), "--mode", "exact"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p_ok.returncode, 0, p_ok.stdout + p_ok.stderr)
            self.assertTrue(json.loads(p_ok.stdout)["ok"])

            rows_b[1]["x"] = float(rows_b[1]["x"]) + 1e-8
            pb_bad = _write(d / "b_bad.csv", _make_csv_rows(rows_b, self.COLUMNS))
            p_bad = subprocess.run(
                [sys.executable, "-B", str(THIS_DIR / "audit_rigid_trajectory.py"), "--trace-a", str(pa), "--trace-b", str(pb_bad), "--mode", "exact"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_bad.returncode, 0)
            self.assertFalse(json.loads(p_bad.stdout)["ok"])

    def test_simivo_physics_r8_11_column_contract_exact_and_schema_gate(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            cols = list(rigid_audit.SIMIVO_PHYSICS_R8_CSV_COLUMNS)
            rows_full = []
            for s in (0, 120, 250, 500):
                rows_full.append({
                    "step": s,
                    "body_id": 1,
                    "px": f"{1.25 + 0.01 * s:.6f}",
                    "py": f"{3.50 - 0.005 * s:.6f}",
                    "rot": f"{0.02 * s:.6f}",
                    "vx": "0.500000",
                    "vy": "-0.000000",
                    "ang_vel": "0.100000",
                    "sleeping": "false" if s < 500 else "true",
                    "contacts": 1 if s >= 120 else 0,
                    "digest": f"0123456789ab{s:04x}",
                })
            rows_restored = [dict(r) for r in rows_full if int(r["step"]) >= 120]
            rows_restored[0]["vy"] = "0.000000"  # -0.0 -> +0.0 canonicalized
            pa = _write(d / "p07_mac_0_500.csv", _make_csv_rows(rows_full, cols))
            pb = _write(d / "p07_restored_120_500.csv", _make_csv_rows(rows_restored, cols))
            ma = _write(d / "ma.json", json.dumps({"pid": 7001}))
            mb = _write(d / "mb.json", json.dumps({"pid": 7002}))

            rep_ok = rigid_audit.compare_rigid_trajectories(
                pa,
                pb,
                mode="exact",
                expect_schema="simivo-physics-r8",
                start_step=120,
                meta_a=ma,
                meta_b=mb,
                require_distinct_process=True,
            )
            self.assertTrue(rep_ok["ok"], rep_ok)

            # Negative: wrong schema (missing digest column) fails --expect-schema simivo-physics-r8
            pa_bad_schema = _write(d / "bad_schema.csv", _make_csv_rows(rows_full, cols[:-1]))
            pb_bad_schema = _write(d / "bad_schema_b.csv", _make_csv_rows(rows_full, cols[:-1]))
            rep_bad = rigid_audit.compare_rigid_trajectories(
                pa_bad_schema, pb_bad_schema, mode="exact", expect_schema="simivo-physics-r8"
            )
            self.assertFalse(rep_bad["ok"])
            self.assertIn("expected_schema_mismatch", {v["rule"] for v in rep_bad["violations"]})


class TestBevyIsolationAuditor(unittest.TestCase):
    def _make_clean_consumers(self, base: Path, crate_name: str = "simivo-rigidbody") -> tuple[Path, Path]:
        c1 = base / "consumer_rts"
        c2 = base / "consumer_evac"
        ident = crate_name.replace("-", "_")
        _write(
            c1 / "Cargo.toml",
            f'[package]\nname = "consumer-rts"\nversion = "0.1.0"\n[dependencies]\n{crate_name} = {{ path = "../engine/crates/rigidbody" }}\n',
        )
        _write(
            c1 / "src" / "lib.rs",
            f"use {ident}::RigidWorld;\npub fn tick_match(w: &mut RigidWorld) {{ w.step(20); }}\n",
        )
        _write(
            c2 / "Cargo.toml",
            f'[package]\nname = "consumer-evac"\nversion = "0.1.0"\n[dependencies]\n{crate_name} = {{ path = "../engine/crates/rigidbody" }}\n',
        )
        _write(
            c2 / "src" / "lib.rs",
            f"pub fn tick_evac(w: &mut {ident}::RigidWorld) {{ w.step(20); }}\n",
        )
        return c1, c2

    def test_clean_synthetic_engine_all_checks_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            eng = _make_clean_mini_engine(d / "engine")
            c1, c2 = self._make_clean_consumers(d)

            tree_all = _write(
                d / "tree_all.txt",
                f"""\
simivo v0.1.0 ({eng})
├── simivo-bevy v0.1.0 ({eng}/crates/bevy)
│   ├── bevy_app v0.20.0-dev ({eng}/vendor/bevy/crates/bevy_app)
│   ├── bevy_asset v0.20.0-dev ({eng}/vendor/bevy/crates/bevy_asset)
│   └── bevy_ecs v0.20.0-dev ({eng}/vendor/bevy/crates/bevy_ecs)
├── simivo-core v0.1.0 ({eng}/crates/core)
└── simivo-rigidbody v0.1.0 ({eng}/crates/rigidbody)
""",
            )
            tree_no_def = _write(
                d / "tree_no_default.txt",
                f"""\
simivo v0.1.0 ({eng})
├── simivo-core v0.1.0 ({eng}/crates/core)
├── simivo-physics v0.1.0 ({eng}/crates/physics)
└── simivo-rigidbody v0.1.0 ({eng}/crates/rigidbody)
""",
            )
            # Cross-host tree_all (NAS path format) should also pass cleanly
            tree_nas = _write(
                d / "tree_nas.txt",
                """\
simivo v0.1.0 (/home/ci-fixture/projects/simivo)
└── simivo-bevy v0.1.0 (/home/ci-fixture/projects/simivo/crates/bevy)
    └── bevy_ecs v0.20.0-dev (/home/ci-fixture/projects/simivo/vendor/bevy/crates/bevy_ecs)
""",
            )
            rep = bevy_audit.run_audit(
                engine_root=eng,
                tree_all=[tree_all, tree_nas],
                tree_no_default=[tree_no_def],
                tree_native=[tree_no_def],
                dual_consumers=[("simivo-rigidbody", [c1, c2])],
            )
            self.assertTrue(rep["ok"], json.dumps(rep, indent=2))

    def test_negative_second_bevy_version_in_cargo_lock_and_tree(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            eng = _make_clean_mini_engine(d / "engine")
            # Inject duplicate bevy_ecs in Cargo.lock
            lock = eng / "Cargo.lock"
            lock.write_text(
                lock.read_text(encoding="utf-8")
                + '\n[[package]]\nname = "bevy_ecs"\nversion = "0.15.0"\nsource = "registry+https://github.com/rust-lang/crates.io-index"\n',
                encoding="utf-8",
            )
            rep = bevy_audit.check_single_embedded_bevy(eng)
            self.assertFalse(rep["ok"])
            rules = {f["rule"] for f in rep["findings"]}
            self.assertIn("bevy_lockfile_duplicate_version", rules)
            self.assertIn("bevy_lockfile_external_source", rules)

            # Inject second Bevy version in cargo tree
            eng2 = _make_clean_mini_engine(d / "engine2")
            tree_dup = _write(
                d / "tree_dup.txt",
                f"""\
simivo v0.1.0 ({eng2})
├── bevy_ecs v0.20.0-dev ({eng2}/vendor/bevy/crates/bevy_ecs)
└── other_dep v1.0.0
    └── bevy_ecs v0.15.2
""",
            )
            rep2 = bevy_audit.check_single_embedded_bevy(eng2, tree_files=[("tree-all", tree_dup)])
            self.assertFalse(rep2["ok"])
            rules2 = {f["rule"] for f in rep2["findings"]}
            self.assertIn("bevy_tree_duplicate_version", rules2)
            self.assertIn("bevy_tree_external_registry", rules2)

    def test_negative_external_crates_io_git_and_outside_path_bevy_deps(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            # 1. crates.io Bevy dep in crate Cargo.toml
            eng1 = _make_clean_mini_engine(d / "e1")
            _write(
                eng1 / "crates" / "rigidbody" / "Cargo.toml",
                '[package]\nname = "simivo-rigidbody"\nversion = "0.1.0"\n[dependencies]\nbevy_math = "0.15"\n',
            )
            r1 = bevy_audit.check_single_embedded_bevy(eng1)
            self.assertFalse(r1["ok"])
            self.assertIn("bevy_external_registry_dependency", {f["rule"] for f in r1["findings"]})

            # 2. git Bevy dep in crate Cargo.toml + cargo tree
            eng2 = _make_clean_mini_engine(d / "e2")
            _write(
                eng2 / "crates" / "rigidbody" / "Cargo.toml",
                '[package]\nname = "simivo-rigidbody"\nversion = "0.1.0"\n[dependencies]\nbevy_ecs = { git = "https://github.com/bevyengine/bevy" }\n',
            )
            tree_git = _write(
                d / "tree_git.txt",
                'simivo v0.1.0 (/tmp/e2)\n└── bevy_ecs v0.20.0-dev (git+https://github.com/bevyengine/bevy#abc123)\n',
            )
            r2 = bevy_audit.check_single_embedded_bevy(eng2, tree_files=[("tree-all", tree_git)])
            self.assertFalse(r2["ok"])
            rules2 = {f["rule"] for f in r2["findings"]}
            self.assertIn("bevy_git_dependency", rules2)
            self.assertIn("bevy_tree_git_source", rules2)

            # 3. External local path outside vendor/bevy
            eng3 = _make_clean_mini_engine(d / "e3")
            ext_bevy = d / "external_bevy" / "bevy_ecs"
            _write(ext_bevy / "Cargo.toml", '[package]\nname = "bevy_ecs"\nversion = "0.20.0-dev"\n')
            _write(
                eng3 / "crates" / "rigidbody" / "Cargo.toml",
                f'[package]\nname = "simivo-rigidbody"\nversion = "0.1.0"\n[dependencies]\nbevy_ecs = {{ path = "{ext_bevy}" }}\n',
            )
            r3 = bevy_audit.check_single_embedded_bevy(eng3)
            self.assertFalse(r3["ok"])
            self.assertIn("bevy_external_path_dependency", {f["rule"] for f in r3["findings"]})

    def test_negative_pure_sim_tree_no_default_leaking_hardware_crates(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            eng = _make_clean_mini_engine(d / "engine")
            for bad_crate in ("wgpu", "cpal", "bevy_audio", "bevy_window", "winit", "rodio", "kira", "symphonia", "simivo-gpu", "objc2-app-kit"):
                tpath = _write(
                    d / f"tree_{bad_crate}.txt",
                    f"simivo v0.1.0 ({eng})\n└── simivo-rigidbody v0.1.0 ({eng}/crates/rigidbody)\n    └── {bad_crate} v0.1.0\n",
                )
                rep = bevy_audit.check_pure_sim_isolation(eng, tree_no_default=[tpath])
                self.assertFalse(rep["ok"], f"{bad_crate} must fail pure-sim isolation")
                self.assertIn("pure_sim_hardware_crate_leak", {f["rule"] for f in rep["findings"]})

            # --tree-no-default leaking Bevy (must be enabled ONLY under --features bevy)
            t_bevy_no_def = _write(
                d / "tree_no_def_bevy.txt",
                f"simivo v0.1.0 ({eng})\n└── simivo-bevy v0.1.0 ({eng}/crates/bevy)\n    └── bevy_asset v0.20.0-dev ({eng}/vendor/bevy/crates/bevy_asset)\n",
            )
            rep_no_def_bevy = bevy_audit.check_pure_sim_isolation(eng, tree_no_default=[t_bevy_no_def])
            self.assertFalse(rep_no_def_bevy["ok"])
            self.assertIn("pure_sim_bevy_crate_leak", {f["rule"] for f in rep_no_def_bevy["findings"]})

            # Native tree leaking bevy_ecs
            t_native = _write(
                d / "tree_native_bad.txt",
                f"simivo v0.1.0 ({eng})\n└── bevy_ecs v0.20.0-dev ({eng}/vendor/bevy/crates/bevy_ecs)\n",
            )
            rep_nat = bevy_audit.check_pure_sim_isolation(eng, tree_native=[t_native])
            self.assertFalse(rep_nat["ok"])
            self.assertIn("native_tree_bevy_leak", {f["rule"] for f in rep_nat["findings"]})

            # Static manifest unconditional hardware dependency in pure-sim closure
            _write(
                eng / "crates" / "rigidbody" / "Cargo.toml",
                '[package]\nname = "simivo-rigidbody"\nversion = "0.1.0"\n[dependencies]\ncpal = "0.15"\n',
            )
            rep_static = bevy_audit.check_pure_sim_isolation(eng)
            self.assertFalse(rep_static["ok"])
            self.assertIn("pure_sim_static_hardware_dep", {f["rule"] for f in rep_static["findings"]})

    def test_r8_crate_boundaries_and_bevy_adapter_isolation(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            # Clean finalized R8 crates pass
            eng_clean = _make_clean_mini_engine(d / "clean")
            rep_ok = bevy_audit.check_r8_crate_boundaries([eng_clean])
            self.assertTrue(rep_ok["ok"], rep_ok)

            # Negative 1: simivo-save adding external hash crate (sha2)
            eng_hash = _make_clean_mini_engine(d / "hash")
            _write(
                eng_hash / "crates" / "save" / "Cargo.toml",
                '[package]\nname = "simivo-save"\nversion = "0.1.0"\n[dependencies]\nserde = "1"\nserde_json = "1"\nsha2 = "0.10"\n',
            )
            rep_hash = bevy_audit.check_r8_crate_boundaries([eng_hash])
            self.assertFalse(rep_hash["ok"])
            self.assertIn("r8_crate_dependency_boundary_violation", {f["rule"] for f in rep_hash["findings"]})

            # Negative 2: simivo-scene depending on simivo-core
            eng_core = _make_clean_mini_engine(d / "core")
            _write(
                eng_core / "crates" / "scene" / "Cargo.toml",
                '[package]\nname = "simivo-scene"\nversion = "0.1.0"\n[dependencies]\nserde = "1"\nsimivo-core = { path = "../core" }\n',
            )
            rep_core = bevy_audit.check_r8_crate_boundaries([eng_core])
            self.assertFalse(rep_core["ok"])
            self.assertIn("r8_crate_depends_on_simivo_core", {f["rule"] for f in rep_core["findings"]})

            # Negative 3: simivo-media depending on bevy_asset & rodio (Bevy adapter outside crates/bevy + audio hw)
            eng_media = _make_clean_mini_engine(d / "media")
            _write(
                eng_media / "crates" / "media" / "Cargo.toml",
                '[package]\nname = "simivo-media"\nversion = "0.1.0"\n[dependencies]\nserde = "1"\nbevy_asset.workspace = true\nrodio = "0.20"\n',
            )
            rep_media = bevy_audit.check_r8_crate_boundaries([eng_media])
            self.assertFalse(rep_media["ok"])
            rules = {f["rule"] for f in rep_media["findings"]}
            self.assertIn("r8_crate_bevy_leak", rules)
            self.assertIn("r8_crate_hardware_dep_leak", rules)
            self.assertIn("bevy_adapter_outside_bevy_crate", rules)

            # Negative 4: simivo-physics adding unauthorized external dep (e.g. libm / rapier2d)
            eng_phys = _make_clean_mini_engine(d / "phys")
            _write(
                eng_phys / "crates" / "physics" / "Cargo.toml",
                '[package]\nname = "simivo-physics"\nversion = "0.1.0"\n[dependencies]\nserde = "1"\nlibm = "0.2"\n',
            )
            rep_phys = bevy_audit.check_r8_crate_boundaries([eng_phys])
            self.assertFalse(rep_phys["ok"])
            self.assertIn("r8_crate_dependency_boundary_violation", {f["rule"] for f in rep_phys["findings"]})

    def test_r8_cross_repo_pin_and_full_edge_single_core(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            r5_eng = d / "r5_engine"
            _write(r5_eng / "Cargo.toml", '[workspace]\nmembers = ["crates/*"]\n')
            _write(r5_eng / "crates" / "core" / "Cargo.toml", '[package]\nname = "simivo-core"\nversion = "0.1.0"\n')

            r8_eng = _make_clean_mini_engine(d / "r8_engine")

            game = d / "game"
            game.mkdir()
            os.symlink(r5_eng, game / ".engine")
            os.symlink(r8_eng, game / ".engine-r8")

            def sha256(p: Path) -> str:
                return hashlib.sha256(p.read_bytes()).hexdigest()

            _write(
                game / "tools" / "engine.sha256",
                f"{sha256(r5_eng / 'crates/core/Cargo.toml')}  crates/core/Cargo.toml\n",
            )
            _write(
                game / "tools" / "r8-modules.sha256",
                "\n".join([
                    f"{sha256(r8_eng / 'Cargo.toml')}  Cargo.toml",
                    f"{sha256(r8_eng / 'crates/scene/Cargo.toml')}  crates/scene/Cargo.toml",
                    f"{sha256(r8_eng / 'crates/save/Cargo.toml')}  crates/save/Cargo.toml",
                    f"{sha256(r8_eng / 'crates/media/Cargo.toml')}  crates/media/Cargo.toml",
                ]) + "\n",
            )
            _write(
                game / "Cargo.lock",
                """\
version = 4

[[package]]
name = "ember-match"
version = "0.1.0"
dependencies = ["simivo-core", "simivo-scene", "simivo-save", "simivo-media"]

[[package]]
name = "simivo-core"
version = "0.1.0"

[[package]]
name = "simivo-scene"
version = "0.1.0"

[[package]]
name = "simivo-save"
version = "0.1.0"

[[package]]
name = "simivo-media"
version = "0.1.0"
""",
            )
            tree_ok = _write(
                d / "game_tree_ok.txt",
                f"""\
ember-match v0.1.0 ({game})
├── simivo-core v0.1.0 ({game}/.engine/crates/core)
├── simivo-scene v0.1.0 ({game}/.engine-r8/crates/scene)
├── simivo-save v0.1.0 ({game}/.engine-r8/crates/save)
└── simivo-media v0.1.0 ({game}/.engine-r8/crates/media)
""",
            )
            pin_ok = bevy_audit.check_r8_cross_repo_pin(game, require_r8_pin=True)
            self.assertTrue(pin_ok["ok"], pin_ok)
            sc_ok = bevy_audit.verify_single_core(tree_files=[("tree-all", tree_ok)], game_root=game)
            self.assertTrue(sc_ok["ok"], sc_ok)

            # Negative 1: tools/r8-modules.sha256 omits Cargo.toml
            _write(
                game / "tools" / "r8-modules.sha256",
                f"{sha256(r8_eng / 'crates/save/Cargo.toml')}  crates/save/Cargo.toml\n",
            )
            pin_no_toml = bevy_audit.check_r8_cross_repo_pin(game, require_r8_pin=True)
            self.assertFalse(pin_no_toml["ok"])
            self.assertIn("r8_pin_missing_root_cargo_toml", {f["rule"] for f in pin_no_toml["findings"]})

            # Negative 2: Full-edge dev-dependency pulls a SECOND simivo-core from .engine-r8/crates/core
            tree_dup_core = _write(
                d / "game_tree_dup_core.txt",
                f"""\
ember-match v0.1.0 ({game})
├── simivo-core v0.1.0 ({game}/.engine/crates/core)
└── simivo-save v0.1.0 ({game}/.engine-r8/crates/save)
    [dev-dependencies]
    └── simivo-core v0.1.0 ({game}/.engine-r8/crates/core)
""",
            )
            sc_dup = bevy_audit.verify_single_core(tree_files=[("tree-all", tree_dup_core)], game_root=game)
            self.assertFalse(sc_dup["ok"])
            rules_dup = {f["rule"] for f in sc_dup["findings"]}
            self.assertIn("multiple_simivo_core_resolved", rules_dup)
            self.assertIn("simivo_core_wrong_source", rules_dup)
            self.assertIn("r8_crate_depends_on_simivo_core", rules_dup)

    def test_negative_missing_or_empty_upstream_licenses(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            for rel in (
                "vendor/bevy/LICENSE-MIT",
                "vendor/bevy/CREDITS.md",
                "vendor/bevy/THIRD_PARTY_NOTICES.txt",
                "vendor/bevy/third_party/bevy_mikktspace/README.md",
                "BEVY.md",
            ):
                eng = _make_clean_mini_engine(d / rel.replace("/", "_"))
                (eng / rel).unlink()
                rep = bevy_audit.check_upstream_licenses(eng)
                self.assertFalse(rep["ok"], f"Missing {rel} must fail")
                self.assertIn("missing_upstream_license_file", {f["rule"] for f in rep["findings"]})

            eng_empty = _make_clean_mini_engine(d / "empty_lic")
            (eng_empty / "vendor/bevy/LICENSE-APACHE").write_text("   \n\t\n", encoding="utf-8")
            rep_e = bevy_audit.check_upstream_licenses(eng_empty)
            self.assertFalse(rep_e["ok"])
            self.assertIn("empty_upstream_license_file", {f["rule"] for f in rep_e["findings"]})

    def test_negative_dual_consumer_single_dev_comment_stub_and_cfg_test_only(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            c_ok, _ = self._make_clean_consumers(d)

            # 1. Single consumer only
            r_one = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok])
            self.assertFalse(r_one["ok"])
            self.assertIn("dual_consumer_insufficient_count", {f["rule"] for f in r_one["findings"]})

            # 2. Same consumer passed twice
            r_same = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_ok])
            self.assertFalse(r_same["ok"])
            self.assertIn("dual_consumer_not_distinct", {f["rule"] for f in r_same["findings"]})

            # 3. dev-dependencies only
            c_dev = d / "c_dev"
            _write(c_dev / "Cargo.toml", '[package]\nname = "c-dev"\nversion = "0.1.0"\n[dev-dependencies]\nsimivo-rigidbody = "0.1"\n')
            _write(c_dev / "src" / "lib.rs", "pub fn f() { let _ = simivo_rigidbody::RigidWorld; }\n")
            r_dev = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_dev])
            self.assertFalse(r_dev["ok"])
            self.assertIn("dual_consumer_dev_only", {f["rule"] for f in r_dev["findings"]})

            # 4. Comment-only mention
            c_cmt = d / "c_cmt"
            _write(c_cmt / "Cargo.toml", '[package]\nname = "c-cmt"\nversion = "0.1.0"\n[dependencies]\nsimivo-rigidbody = "0.1"\n')
            _write(c_cmt / "src" / "lib.rs", "// TODO: integrate simivo_rigidbody::RigidWorld\npub fn f() {}\n")
            r_cmt = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_cmt])
            self.assertFalse(r_cmt["ok"])
            self.assertIn("dual_consumer_stub_or_comment_only", {f["rule"] for f in r_cmt["findings"]})

            # 5. `use simivo_rigidbody as _;` stub
            c_stub = d / "c_stub"
            _write(c_stub / "Cargo.toml", '[package]\nname = "c-stub"\nversion = "0.1.0"\n[dependencies]\nsimivo-rigidbody = "0.1"\n')
            _write(c_stub / "src" / "lib.rs", "use simivo_rigidbody as _;\npub fn f() {}\n")
            r_stub = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_stub])
            self.assertFalse(r_stub["ok"])
            self.assertIn("dual_consumer_stub_or_comment_only", {f["rule"] for f in r_stub["findings"]})

            # 6. `#[cfg(test)]`-only usage
            c_test = d / "c_test"
            _write(c_test / "Cargo.toml", '[package]\nname = "c-test"\nversion = "0.1.0"\n[dependencies]\nsimivo-rigidbody = "0.1"\n')
            _write(
                c_test / "src" / "lib.rs",
                "pub fn prod() {}\n#[cfg(test)]\nmod tests {\n    use simivo_rigidbody::RigidWorld;\n    #[test]\n    fn t() { let mut w = RigidWorld; w.step(20); }\n}\n",
            )
            r_test = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_test])
            self.assertFalse(r_test["ok"])
            self.assertIn("dual_consumer_stub_or_comment_only", {f["rule"] for f in r_test["findings"]})

            # 7. Unused import / pure re-export without invocation
            c_reexp = d / "c_reexp"
            _write(c_reexp / "Cargo.toml", '[package]\nname = "c-reexp"\nversion = "0.1.0"\n[dependencies]\nsimivo-rigidbody = "0.1"\n')
            _write(c_reexp / "src" / "lib.rs", "pub use simivo_rigidbody::RigidWorld;\n")
            r_reexp = bevy_audit.check_dual_consumer("simivo-rigidbody", [c_ok, c_reexp])
            self.assertFalse(r_reexp["ok"])
            self.assertIn("dual_consumer_stub_or_comment_only", {f["rule"] for f in r_reexp["findings"]})

    def test_negative_rw_reference_in_crates_and_game_rule_leak_in_new_r8_crate(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            eng = _make_clean_mini_engine(d / "engine")
            # RW mention inside crates/ (hard-forbidden, cannot be allowlisted)
            _write(
                eng / "crates" / "rigidbody" / "src" / "solver.rs",
                "// Ported impulse logic from Rusted Warfare\npub fn solve() {}\n",
            )
            rep_rw = bevy_audit.check_rw_independence(eng, allowlist=("**",))
            self.assertFalse(rep_rw["ok"])
            self.assertIn("rw_source_leak", {f["rule"] for f in rep_rw["findings"]})

            # Game-specific Ember Basin rule leak in brand-new R8 crate `crates/save`
            eng2 = _make_clean_mini_engine(d / "engine2")
            _write(eng2 / "crates" / "save" / "Cargo.toml", '[package]\nname = "simivo-save"\nversion = "0.1.0"\n')
            _write(
                eng2 / "crates" / "save" / "src" / "lib.rs",
                "pub struct BarracksSaveSlot { pub credits: u32 }\n",
            )
            rep_leak = bevy_audit.check_game_rule_leak(eng2)
            self.assertFalse(rep_leak["ok"])
            self.assertIn("save", rep_leak["scanned_crates"])
            self.assertIn("game_rule_leak", {f["rule"] for f in rep_leak["findings"]})

    def test_cli_exit_codes(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            eng = _make_clean_mini_engine(d / "engine")
            p_ok = subprocess.run(
                [sys.executable, "-B", str(THIS_DIR / "audit_bevy_isolation.py"), "--engine-root", str(eng)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(p_ok.returncode, 0, p_ok.stdout + p_ok.stderr)
            self.assertTrue(json.loads(p_ok.stdout)["ok"])

            (eng / "vendor" / "bevy" / "CREDITS.md").unlink()
            p_bad = subprocess.run(
                [sys.executable, "-B", str(THIS_DIR / "audit_bevy_isolation.py"), "--engine-root", str(eng)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(p_bad.returncode, 0)
            self.assertFalse(json.loads(p_bad.stdout)["ok"])


if __name__ == "__main__":
    unittest.main()
