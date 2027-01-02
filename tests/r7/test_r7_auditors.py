#!/usr/bin/env python3
"""Comprehensive stdlib unittest suite for Simivo R7 auditors (positive & adversarial negative fixtures)."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

R7_DIR = Path(__file__).resolve().parent
if str(R7_DIR) not in sys.path:
    sys.path.insert(0, str(R7_DIR))

import audit_independence as ind  # noqa: E402
import audit_replay_diff as rdiff  # noqa: E402

SIMIVO_CSV_HEADER = (
    "step,scenario,generation,tick,state_hash,selected,selection_hash,"
    "commands,command_hash,affected,jam,queued,moving,arrived,engaged_a,engaged_b"
)


def _write(path: Path, content: str | bytes) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    if isinstance(content, bytes):
        path.write_bytes(content)
    else:
        path.write_text(content, encoding="utf-8")
    return path


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _init_git_repo(repo_dir: Path) -> str:
    """Create a minimal local git commit in a temp directory and return its HEAD SHA."""
    env = {
        **os.environ,
        "GIT_AUTHOR_NAME": "Simivo Test",
        "GIT_AUTHOR_EMAIL": "test@simivo.invalid",
        "GIT_COMMITTER_NAME": "Simivo Test",
        "GIT_COMMITTER_EMAIL": "test@simivo.invalid",
    }
    subprocess.run(["git", "init", "-q"], cwd=repo_dir, check=True, env=env)
    subprocess.run(["git", "add", "."], cwd=repo_dir, check=True, env=env)
    subprocess.run(["git", "commit", "-q", "-m", "fixture baseline"], cwd=repo_dir, check=True, env=env)
    return subprocess.check_output(["git", "-C", str(repo_dir), "rev-parse", "HEAD"], text=True).strip()


def _build_clean_workspace(root: Path) -> dict[str, Path | str]:
    """Build clean mock R5 engine, R7 engine, and game workspace with pins, symlinks, and cargo tree."""
    r5_engine = root / "simivo-r5"
    _write(r5_engine / "Cargo.toml", '[workspace]\nmembers = ["crates/*"]\n')
    _write(
        r5_engine / "crates/core/Cargo.toml",
        '[package]\nname = "simivo-core"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(r5_engine / "crates/core/src/lib.rs", "pub struct Schedule;\npub struct Tick { pub index: u64 }\n")
    r5_sha = _init_git_repo(r5_engine)

    r7_engine = root / "simivo-r7"
    _write(
        r7_engine / "AGENTS.md",
        "# Rules\nSimivo must remain independent of Rusted Warfare (铁锈战争).\n",
    )
    _write(
        r7_engine / "Cargo.toml",
        '[workspace]\nmembers = ["crates/*"]\n[package]\nname = "simivo"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(r7_engine / "src/lib.rs", "pub fn engine_version() -> u32 { 7 }\n")
    _write(
        r7_engine / "crates/core/Cargo.toml",
        '[package]\nname = "simivo-core"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(r7_engine / "crates/core/src/lib.rs", "pub struct Schedule;\n")
    _write(
        r7_engine / "crates/spatial/Cargo.toml",
        '[package]\nname = "simivo-spatial"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(r7_engine / "crates/spatial/src/lib.rs", "pub struct GridIndex;\n")
    _write(
        r7_engine / "crates/navigation/Cargo.toml",
        '[package]\nname = "simivo-navigation"\nversion = "0.1.0"\nedition = "2024"\n\n'
        '[dependencies]\nsimivo-spatial = { path = "../spatial" }\n',
    )
    _write(
        r7_engine / "crates/navigation/src/lib.rs",
        "use simivo_spatial::GridIndex;\n"
        "pub struct NavGrid { _idx: GridIndex }\n"
        "pub fn find_path(start: (i32, i32), goal: (i32, i32)) -> Option<Vec<(i32, i32)>> {\n"
        "    let _ = (start, goal);\n"
        "    Some(Vec::new())\n"
        "}\n",
    )
    _write(
        r7_engine / "crates/physics/Cargo.toml",
        '[package]\nname = "simivo-physics"\nversion = "0.1.0"\nedition = "2024"\n\n'
        '[dependencies]\nserde = "1"\n',
    )
    _write(
        r7_engine / "crates/physics/src/lib.rs",
        "pub struct ColliderSet;\n"
        "pub fn raycast(origin: [f32; 2], dir: [f32; 2]) -> Option<f32> {\n"
        "    let _ = (origin, dir);\n"
        "    None\n"
        "}\n",
    )
    _write(
        r7_engine / "crates/ai/Cargo.toml",
        '[package]\nname = "simivo-ai"\nversion = "0.1.0"\nedition = "2024"\n',
    )
    _write(
        r7_engine / "crates/ai/src/lib.rs",
        "pub struct StateMachine;\n"
        "pub struct PerceptionMemory;\n"
        "pub fn tick_memory(_m: &mut PerceptionMemory, _tick: u64) {}\n",
    )
    # Scene consumer (2nd consumer outside RTS game).
    _write(
        r7_engine / "crates/scenes/Cargo.toml",
        '[package]\nname = "simivo-scenes"\nversion = "0.1.0"\nedition = "2024"\n\n'
        '[dependencies]\n'
        'simivo-navigation = { path = "../navigation" }\n'
        'simivo-physics = { path = "../physics" }\n'
        'simivo-ai = { path = "../ai" }\n',
    )
    _write(
        r7_engine / "crates/scenes/src/lib.rs",
        "use simivo_navigation::find_path;\n"
        "use simivo_physics::raycast;\n"
        "use simivo_ai::{PerceptionMemory, tick_memory};\n\n"
        "pub fn step_city_scene() {\n"
        "    let _p = find_path((0, 0), (5, 5));\n"
        "    let _hit = raycast([0.0, 0.0], [1.0, 0.0]);\n"
        "    let mut mem = PerceptionMemory;\n"
        "    tick_memory(&mut mem, 1);\n"
        "}\n",
    )
    _write(
        r7_engine / "Cargo.lock",
        'version = 4\n\n'
        '[[package]]\nname = "simivo-core"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "simivo-spatial"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "simivo-navigation"\nversion = "0.1.0"\ndependencies = ["simivo-spatial"]\n\n'
        '[[package]]\nname = "simivo-physics"\nversion = "0.1.0"\ndependencies = ["serde"]\n\n'
        '[[package]]\nname = "simivo-ai"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "serde"\nversion = "1.0.230"\n'
        'source = "registry+https://github.com/rust-lang/crates.io-index"\n',
    )
    r7_sha = _init_git_repo(r7_engine)

    game = root / "simivo-rts"
    game.mkdir(parents=True, exist_ok=True)
    os.symlink(r5_engine, game / ".engine")
    os.symlink(r7_engine, game / ".engine-r7")
    _write(
        game / "Cargo.toml",
        '[workspace]\nmembers = ["crates/match", "ai"]\nexclude = [".engine", ".engine-r7"]\n',
    )
    _write(
        game / "crates/match/Cargo.toml",
        '[package]\nname = "ember-match"\nversion = "0.1.0"\nedition = "2024"\n\n'
        '[dependencies]\n'
        'simivo-core = { path = "../../.engine/crates/core" }\n'
        'simivo-navigation = { path = "../../.engine-r7/crates/navigation" }\n'
        'simivo-physics = { path = "../../.engine-r7/crates/physics" }\n',
    )
    _write(
        game / "crates/match/src/movement.rs",
        "use simivo_navigation::find_path;\n"
        "use simivo_physics::raycast;\n\n"
        "pub fn march(start: (i32, i32), goal: (i32, i32)) -> Option<Vec<(i32, i32)>> {\n"
        "    let _los = raycast([0.0, 0.0], [1.0, 0.0]);\n"
        "    find_path(start, goal)\n"
        "}\n",
    )
    # Formation connected-component flood (no path backtracking): MUST NOT false-positive.
    _write(
        game / "crates/match/src/formation.rs",
        "const STEPS: [(i32, i32); 4] = [(0, -1), (1, 0), (0, 1), (-1, 0)];\n"
        "pub fn flood_component(seed: usize, comp: &mut [u16], queue: &mut [usize]) -> Vec<usize> {\n"
        "    let mut cells = Vec::new();\n"
        "    let (mut head, mut tail) = (0usize, 1usize);\n"
        "    queue[0] = seed;\n"
        "    while head < tail {\n"
        "        let c = queue[head];\n"
        "        head += 1;\n"
        "        cells.push(c);\n"
        "        for (_dx, _dy) in STEPS {\n"
        "            comp[c] = 1;\n"
        "        }\n"
        "    }\n"
        "    cells\n"
        "}\n",
    )
    _write(
        game / "ai/Cargo.toml",
        '[package]\nname = "ember-ai"\nversion = "0.1.0"\nedition = "2024"\n\n'
        '[dependencies]\nsimivo-ai = { path = "../.engine-r7/crates/ai" }\n',
    )
    _write(
        game / "ai/src/lib.rs",
        "use simivo_ai::{PerceptionMemory, tick_memory};\n"
        "pub fn update_ai(mem: &mut PerceptionMemory, tick: u64) {\n"
        "    tick_memory(mem, tick);\n"
        "}\n",
    )
    _write(
        game / "Cargo.lock",
        'version = 4\n\n'
        '[[package]]\nname = "ember-match"\nversion = "0.1.0"\n'
        'dependencies = ["simivo-core", "simivo-navigation", "simivo-physics"]\n\n'
        '[[package]]\nname = "ember-ai"\nversion = "0.1.0"\ndependencies = ["simivo-ai"]\n\n'
        '[[package]]\nname = "simivo-core"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "simivo-spatial"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "simivo-navigation"\nversion = "0.1.0"\ndependencies = ["simivo-spatial"]\n\n'
        '[[package]]\nname = "simivo-physics"\nversion = "0.1.0"\ndependencies = ["serde"]\n\n'
        '[[package]]\nname = "simivo-ai"\nversion = "0.1.0"\n\n'
        '[[package]]\nname = "serde"\nversion = "1.0.230"\n'
        'source = "registry+https://github.com/rust-lang/crates.io-index"\n',
    )
    # Pin files: tools/engine.sha256 & tools/r7-modules.sha256
    _write(
        game / "tools/engine.sha256",
        f"{_sha256_bytes((r5_engine / 'crates/core/Cargo.toml').read_bytes())}  crates/core/Cargo.toml\n"
        f"{_sha256_bytes((r5_engine / 'crates/core/src/lib.rs').read_bytes())}  crates/core/src/lib.rs\n",
    )
    _write(
        game / "tools/r7-modules.sha256",
        f"{_sha256_bytes((r7_engine / 'crates/navigation/Cargo.toml').read_bytes())}  crates/navigation/Cargo.toml\n"
        f"{_sha256_bytes((r7_engine / 'crates/physics/Cargo.toml').read_bytes())}  crates/physics/Cargo.toml\n"
        f"{_sha256_bytes((r7_engine / 'crates/ai/Cargo.toml').read_bytes())}  crates/ai/Cargo.toml\n",
    )

    cargo_tree = root / "cargo-tree.txt"
    _write(
        cargo_tree,
        f"ember-match v0.1.0 ({game / 'crates/match'})\n"
        f"├── simivo-core v0.1.0 ({game / '.engine/crates/core'})\n"
        f"├── simivo-navigation v0.1.0 ({game / '.engine-r7/crates/navigation'})\n"
        f"│   └── simivo-spatial v0.1.0 ({game / '.engine-r7/crates/spatial'})\n"
        f"└── simivo-physics v0.1.0 ({game / '.engine-r7/crates/physics'})\n"
        f"    └── serde v1.0.230\n\n"
        f"ember-ai v0.1.0 ({game / 'ai'})\n"
        f"└── simivo-ai v0.1.0 ({game / '.engine-r7/crates/ai'})\n",
    )
    return {
        "r5_engine": r5_engine,
        "r5_sha": r5_sha,
        "r7_engine": r7_engine,
        "r7_sha": r7_sha,
        "game": game,
        "cargo_tree": cargo_tree,
    }


def _make_csv_rows(count: int = 5) -> list[str]:
    rows = []
    for step in range(1, count + 1):
        rows.append(
            f"{step},sandbox,1,{step},{step:016x},10,00000000000000aa,0,cbf29ce484222325,0,0,0,0,0,0,0"
        )
    return rows


def _make_simivo_archive(rows: list[str], *, magic: str = "SIMIVO-REPLAY/2", rules: str | None = "simivo-r5-regroup") -> bytes:
    frames = []
    for idx, row in enumerate(rows, start=1):
        expected = rdiff.simivo_frame_digest(magic, rules, row.encode("utf-8"))
        frames.append({"step": idx, "inputs": [], "expected": expected})
    archive: dict[str, object] = {
        "start": {"Sandbox": {"count": 100}},
        "step_ms": 20,
        "steps": len(frames),
        "events": 0,
        "frames": frames,
    }
    if rules is not None:
        archive["rules"] = rules
    payload = json.dumps(archive, separators=(",", ":")).encode("utf-8")
    end_hex = f"{rdiff.fnv1a64(payload):016x}"
    return f"{magic}\n".encode("utf-8") + payload + f"\nEND {end_hex}\n".encode("utf-8")


def _make_ember_tape(
    rows_spec: list[dict[str, object]],
    *,
    fmt: str = rdiff.EMBER_R7_FORMAT,
    version: int = 1,
    rules: str | None = rdiff.EMBER_R7_RULES,
    include_frame_digest: bool = False,
    seed: int = 1380930894,
    limit: int = 100,
    include_footer: bool = True,
) -> tuple[bytes, dict[str, object]]:
    header: dict[str, object] = {
        "format": fmt,
        "version": version,
        "seed": seed,
        "generation": 1,
        "step_ms": 20,
        "west": "commander",
        "limit": limit,
    }
    if rules is not None:
        header["rules"] = rules

    chunks: list[bytes] = []
    checksum = rdiff.FNV_OFFSET

    h_line = (json.dumps(header, separators=(",", ":")) + "\n").encode("utf-8")
    checksum = rdiff.fnv1a64(h_line, checksum)
    chunks.append(h_line)

    last_row: dict[str, object] = {}
    for row in rows_spec:
        obj = dict(row)
        if include_frame_digest:
            canonical = json.dumps(obj, separators=(",", ":"), sort_keys=True).encode("utf-8")
            tag = f"{fmt}/{version}/{rules or ''}\n".encode("utf-8")
            obj["frame_digest"] = f"{rdiff.fnv1a64(tag + canonical):016x}"
        line = (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")
        checksum = rdiff.fnv1a64(line, checksum)
        chunks.append(line)
        last_row = obj

    checksum_hex = f"{checksum:016x}"
    if include_footer:
        footer = {"end": len(rows_spec), "checksum": checksum_hex}
        chunks.append((json.dumps(footer, separators=(",", ":")) + "\n").encode("utf-8"))

    summary: dict[str, object] = {
        "format": fmt,
        "version": version,
        "seed": seed,
        "generation": last_row.get("generation", 1),
        "west": "commander",
        "steps": len(rows_spec),
        "outcome": last_row.get("outcome", "running"),
        "reason": "hq_destroyed" if last_row.get("outcome") in ("west", "east") else "limit",
        "hq_hp": last_row.get("hq_hp", [1400, 1400]),
        "credits": last_row.get("credits", [650, 650]),
        "hash": last_row.get("hash", "0000000000000000"),
        "checksum": checksum_hex,
    }
    if rules is not None:
        summary["rules"] = rules
    return b"".join(chunks), summary


def _sample_ember_rows(count: int = 4, *, finish_west: bool = True) -> list[dict[str, object]]:
    gen1_u1 = (1 << 32) | 2
    rows: list[dict[str, object]] = []
    for tick in range(count):
        is_last = tick == count - 1
        outcome = "west" if (finish_west and is_last) else "running"
        hq_hp = [1400, 0] if (finish_west and is_last) else [1400, 1400 - tick * 100]
        west_cmds = [{"op": "move", "units": [gen1_u1], "to": {"x": 10 + tick, "y": 10}}] if tick == 0 else []
        west_rcpts = [{"index": 0, "ok": True, "error": None, "id": None}] if tick == 0 else []
        rows.append({
            "tick": tick,
            "generation": 1,
            "west": west_cmds,
            "east": [],
            "receipts": [west_rcpts, []],
            "hq_hp": hq_hp,
            "credits": [650 + tick * 45, 650],
            "events": [],
            "outcome": outcome,
            "hash": f"{(tick + 1):016x}",
        })
    return rows


class TestAuditIndependence(unittest.TestCase):
    def test_clean_workspace_all_checks_pass(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            game = ws["game"]
            assert isinstance(r7, Path) and isinstance(game, Path)
            report = ind.run_audit(
                engine_root=r7,
                game_root=game,
                expected_r5_sha=str(ws["r5_sha"]),
                expected_r7_sha=str(ws["r7_sha"]),
                require_r7_pin=True,
                verify_single_core_flag=True,
                cargo_tree_path=ws["cargo_tree"],  # type: ignore[arg-type]
                dual_consumers=[
                    ("simivo-navigation", [game / "crates/match", r7 / "crates/scenes"]),
                    ("simivo-physics", [game / "crates/match", r7 / "crates/scenes"]),
                    ("simivo-ai", [game / "ai", r7 / "crates/scenes"]),
                ],
                check_anti_fallback_flag=True,
            )
            self.assertTrue(report["ok"], msg=json.dumps(report, indent=2))
            self.assertEqual(report["findings"], [])
            # Verify AGENTS.md RW mention was allowlisted rather than flagged.
            self.assertGreaterEqual(len(report["checks"]["rw_independence"]["allowlisted_mentions"]), 1)

    def test_negative_rw_leak_in_cargo_toml_and_lockfile(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            assert isinstance(r7, Path)
            _write(
                r7 / "crates/navigation/Cargo.toml",
                '[package]\nname = "simivo-navigation"\nversion = "0.1.0"\n\n'
                '[dependencies]\nrusted-warfare-path = { path = "../../../rusted-warfare-rust" }\n',
            )
            _write(
                r7 / "Cargo.lock",
                'version = 4\n\n[[package]]\nname = "rusted-warfare-core"\nversion = "0.1.0"\n',
            )
            res = ind.check_rw_independence(r7)
            self.assertFalse(res["ok"])
            rules = {f["rule"] for f in res["findings"]}
            self.assertIn("rw_dependency_leak", rules)
            self.assertIn("rw_lockfile_leak", rules)

    def test_negative_rw_in_source_overrides_allowlist(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            assert isinstance(r7, Path)
            _write(
                r7 / "crates/navigation/src/lib.rs",
                "// Ported from Rusted Warfare unit pathing\npub fn rw_units_step() {}\n",
            )
            # Even if caller attempts to allowlist crates/**, hard-forbidden paths MUST still fail.
            res = ind.check_rw_independence(r7, allowlist=("crates/**", "AGENTS.md"))
            self.assertFalse(res["ok"])
            self.assertTrue(any(f["rule"] == "rw_source_leak" for f in res["findings"]))

    def test_negative_rw_in_cargo_tree(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            tree = Path(tmp) / "bad-tree.txt"
            _write(tree, "simivo-navigation v0.1.0 (/tmp/simivo/crates/navigation)\n└── rw-rust v0.1.0 (/tmp/rusted-warfare-rust)\n")
            res = ind.check_rw_independence(r7, cargo_tree_path=tree)  # type: ignore[arg-type]
            self.assertFalse(res["ok"])
            self.assertTrue(any(f["rule"] == "rw_cargo_tree_leak" for f in res["findings"]))

    def test_negative_game_rule_leak_in_generic_engine_crates(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            assert isinstance(r7, Path)
            _write(
                r7 / "crates/navigation/src/lib.rs",
                "pub enum UnitKind { Barracks, Artillery, Hq, Rifle, AntiArmor, Engineer, Turret }\n"
                "pub struct EmberBasinState { pub credits: u32, pub ore_mine: u32 }\n",
            )
            _write(
                r7 / "crates/ai/Cargo.toml",
                '[package]\nname = "simivo-ai"\nversion = "0.1.0"\n'
                'description = "AI extracted from ember_match"\n',
            )
            res = ind.check_game_rule_leak(r7)
            self.assertFalse(res["ok"])
            found_terms = {str(f["detail"].get("term", "")).lower() for f in res["findings"]}
            for expected in ("barracks", "artillery", "hq", "rifle", "engineer", "turret", "credits", "ore", "mine"):
                self.assertIn(expected, found_terms, msg=f"Missing leaked term {expected} in {found_terms}")
            self.assertTrue(any("ember" in t for t in found_terms))

    def test_clean_generic_identifiers_do_not_false_positive(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            assert isinstance(r7, Path)
            _write(
                r7 / "crates/navigation/src/lib.rs",
                "// Core routing heuristics: determine score, combine more layers.\n"
                "pub fn determine_core_score(more_nodes: usize, combine_cost: u32) -> u32 {\n"
                "    (more_nodes as u32).saturating_add(combine_cost)\n"
                "}\n",
            )
            res = ind.check_game_rule_leak(r7)
            self.assertTrue(res["ok"], msg=json.dumps(res, indent=2))

    def test_negative_dual_consumer_single_only_and_stub_variants(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ws = _build_clean_workspace(root)
            game = ws["game"]
            assert isinstance(game, Path)

            # Case 1: Second consumer missing both dependency and usage.
            c_missing = root / "consumer-missing"
            _write(c_missing / "Cargo.toml", '[package]\nname = "c-missing"\nversion = "0.1.0"\n')
            _write(c_missing / "src/lib.rs", "pub fn noop() {}\n")
            res1 = ind.check_dual_consumer("simivo-navigation", [game / "crates/match", c_missing])
            self.assertFalse(res1["ok"])
            rules1 = {f["rule"] for f in res1["findings"]}
            self.assertIn("dual_consumer_missing_dependency", rules1)
            self.assertIn("dual_consumer_missing_usage", rules1)

            # Case 2: Comment-only mention in second consumer.
            c_comment = root / "consumer-comment"
            _write(
                c_comment / "Cargo.toml",
                '[package]\nname = "c-comment"\nversion = "0.1.0"\n[dependencies]\nsimivo-navigation = "0.1"\n',
            )
            _write(c_comment / "src/lib.rs", "// TODO: use simivo_navigation::find_path;\npub fn noop() {}\n")
            res2 = ind.check_dual_consumer("simivo-navigation", [game / "crates/match", c_comment])
            self.assertFalse(res2["ok"])
            self.assertTrue(any(f["rule"] == "dual_consumer_stub_or_comment_only" for f in res2["findings"]))

            # Case 3: Unused / underscore stub import.
            c_stub = root / "consumer-stub"
            _write(
                c_stub / "Cargo.toml",
                '[package]\nname = "c-stub"\nversion = "0.1.0"\n[dependencies]\nsimivo-navigation = "0.1"\n',
            )
            _write(c_stub / "src/lib.rs", "use simivo_navigation as _;\nuse simivo_navigation::NavGrid;\npub fn noop() {}\n")
            res3 = ind.check_dual_consumer("simivo-navigation", [game / "crates/match", c_stub])
            self.assertFalse(res3["ok"])
            self.assertTrue(any(f["rule"] == "dual_consumer_stub_or_comment_only" for f in res3["findings"]))

            # Case 4: Usage hidden only inside #[cfg(test)] and [dev-dependencies].
            c_test_only = root / "consumer-test-only"
            _write(
                c_test_only / "Cargo.toml",
                '[package]\nname = "c-test"\nversion = "0.1.0"\n[dev-dependencies]\nsimivo-navigation = "0.1"\n',
            )
            _write(
                c_test_only / "src/lib.rs",
                "pub fn prod() {}\n#[cfg(test)]\nmod tests {\n"
                "    use simivo_navigation::find_path;\n"
                "    #[test] fn t() { let _ = find_path((0, 0), (1, 1)); }\n"
                "}\n",
            )
            res4 = ind.check_dual_consumer("simivo-navigation", [game / "crates/match", c_test_only])
            self.assertFalse(res4["ok"])
            rules4 = {f["rule"] for f in res4["findings"]}
            self.assertIn("dual_consumer_dev_only", rules4)
            self.assertIn("dual_consumer_stub_or_comment_only", rules4)

            # Case 5: Duplicate consumer path.
            res5 = ind.check_dual_consumer("simivo-navigation", [game / "crates/match", game / "crates/match"])
            self.assertFalse(res5["ok"])
            self.assertTrue(any(f["rule"] == "dual_consumer_not_distinct" for f in res5["findings"]))

    def test_negative_anti_fallback_bfs_in_route_and_movement(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            match_src = Path(tmp) / "crates/match/src"
            _write(
                match_src / "route.rs",
                "use std::collections::VecDeque;\n"
                "const STEPS: [(i32, i32); 4] = [(0, -1), (1, 0), (0, 1), (-1, 0)];\n"
                "pub(crate) fn path(start: usize, goal: usize) -> Option<VecDeque<usize>> {\n"
                "    let mut parent = [usize::MAX; 64];\n"
                "    let mut q = VecDeque::new();\n"
                "    q.push_back(start);\n"
                "    while let Some(curr) = q.pop_front() {\n"
                "        for (dx, dy) in STEPS { let _ = (dx, dy, curr); }\n"
                "        parent[goal] = curr;\n"
                "        let mut out = VecDeque::new();\n"
                "        out.push_front(goal);\n"
                "        return Some(out);\n"
                "    }\n"
                "    None\n"
                "}\n",
            )
            _write(
                match_src / "movement.rs",
                "pub fn march(s: usize, g: usize) {\n"
                "    let _p = simivo_navigation::find_path(s, g).or_else(|| route::path(s, g));\n"
                "}\n",
            )
            res = ind.check_anti_fallback(match_src)
            self.assertFalse(res["ok"])
            rules = {f["rule"] for f in res["findings"]}
            self.assertIn("anti_fallback_hand_rolled_bfs", rules)
            self.assertIn("anti_fallback_wiring", rules)
            self.assertIn("anti_fallback_route_call", rules)

    def test_verify_single_core_negatives_and_r7_dep_bounds(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ws = _build_clean_workspace(root)
            r7 = ws["r7_engine"]
            game = ws["game"]
            assert isinstance(r7, Path) and isinstance(game, Path)

            # Negative 1: Two simivo-core packages resolved (.engine AND .engine-r7).
            dup_tree = root / "dup-core-tree.txt"
            _write(
                dup_tree,
                f"ember-match v0.1.0 ({game / 'crates/match'})\n"
                f"├── simivo-core v0.1.0 ({game / '.engine/crates/core'})\n"
                f"└── simivo-navigation v0.1.0 ({game / '.engine-r7/crates/navigation'})\n"
                f"    └── simivo-core v0.1.0 ({game / '.engine-r7/crates/core'})\n",
            )
            res_dup = ind.verify_single_core(cargo_tree_path=dup_tree, game_root=game)
            self.assertFalse(res_dup["ok"])
            rules_dup = {f["rule"] for f in res_dup["findings"]}
            self.assertIn("multiple_simivo_core_resolved", rules_dup)
            self.assertIn("simivo_core_wrong_source", rules_dup)
            self.assertIn("r7_crate_depends_on_simivo_core", rules_dup)

            # Negative 2: Single simivo-core but resolved from .engine-r7 instead of .engine.
            wrong_src_tree = root / "wrong-src-tree.txt"
            _write(
                wrong_src_tree,
                f"ember-match v0.1.0 ({game / 'crates/match'})\n"
                f"└── simivo-core v0.1.0 ({game / '.engine-r7/crates/core'})\n",
            )
            res_wrong = ind.verify_single_core(cargo_tree_path=wrong_src_tree, game_root=game)
            self.assertFalse(res_wrong["ok"])
            self.assertTrue(any(f["rule"] == "simivo_core_wrong_source" for f in res_wrong["findings"]))

            # Negative 3: Single simivo-core from .engine, BUT simivo-physics depends on it via (*) dedup!
            dedup_leak_tree = root / "dedup-leak-tree.txt"
            _write(
                dedup_leak_tree,
                f"ember-match v0.1.0 ({game / 'crates/match'})\n"
                f"├── simivo-core v0.1.0 ({game / '.engine/crates/core'})\n"
                f"└── simivo-physics v0.1.0 ({game / '.engine-r7/crates/physics'})\n"
                f"    └── simivo-core v0.1.0 ({game / '.engine/crates/core'}) (*)\n",
            )
            res_dedup = ind.verify_single_core(cargo_tree_path=dedup_leak_tree, game_root=game)
            self.assertFalse(res_dedup["ok"])
            self.assertTrue(any(f["rule"] == "r7_crate_depends_on_simivo_core" for f in res_dedup["findings"]))

            # Negative 4: R7 crate Cargo.toml violates std-only / zero-simivo-core bounds.
            _write(
                r7 / "crates/ai/Cargo.toml",
                '[package]\nname = "simivo-ai"\nversion = "0.1.0"\n\n'
                '[dependencies]\nsimivo-core = { path = "../core" }\nserde = "1"\n',
            )
            res_manifest = ind.verify_single_core(
                cargo_tree_path=ws["cargo_tree"],  # type: ignore[arg-type]
                engine_root=r7,
                game_root=game,
            )
            self.assertFalse(res_manifest["ok"])
            rules_m = {f["rule"] for f in res_manifest["findings"]}
            self.assertIn("r7_crate_depends_on_simivo_core", rules_m)
            self.assertIn("r7_crate_dependency_boundary_violation", rules_m)

    def test_negative_provenance_pins_sha_git_and_forbidden_deps(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ws = _build_clean_workspace(root)
            r7 = ws["r7_engine"]
            game = ws["game"]
            assert isinstance(r7, Path) and isinstance(game, Path)

            # Tamper pinned R7 module file.
            _write(r7 / "crates/ai/Cargo.toml", '[package]\nname = "simivo-ai"\nversion = "0.1.1"\n')
            # Add unexpected git+ dep in lockfile and forbidden dep in cargo tree.
            _write(
                r7 / "Cargo.lock",
                'version = 4\n\n[[package]]\nname = "rogue-git"\nversion = "0.1.0"\n'
                'source = "git+https://example.invalid/rogue.git#deadbeef"\n',
            )
            bad_tree = root / "bad-prov-tree.txt"
            _write(
                bad_tree,
                f"simivo-scenes v0.1.0 ({r7 / 'crates/scenes'})\n"
                f"├── wgpu v31.0.0\n"
                f"└── stray-local v0.1.0 (/tmp/outside-simivo/stray)\n",
            )
            res = ind.check_provenance(
                engine_root=r7,
                game_root=game,
                expected_r5_sha="0000000000000000000000000000000000000000",
                expected_r7_sha=str(ws["r7_sha"]),
                require_r7_pin=True,
                cargo_tree_path=bad_tree,
                forbidden_deps=("wgpu",),
            )
            self.assertFalse(res["ok"])
            rules = {f["rule"] for f in res["findings"]}
            self.assertIn("provenance_engine_sha_mismatch", rules)
            self.assertIn("provenance_pin_hash_mismatch", rules)
            self.assertIn("provenance_unexpected_git_dep", rules)
            self.assertIn("provenance_forbidden_dep", rules)
            self.assertIn("provenance_external_path_dep", rules)

    def test_cli_independence_exit_codes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            ws = _build_clean_workspace(Path(tmp))
            r7 = ws["r7_engine"]
            game = ws["game"]
            assert isinstance(r7, Path) and isinstance(game, Path)

            ok_proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(R7_DIR / "audit_independence.py"),
                    "--engine-root",
                    str(r7),
                    "--game-root",
                    str(game),
                    "--expected-r5-sha",
                    str(ws["r5_sha"]),
                    "--expected-r7-sha",
                    str(ws["r7_sha"]),
                    "--require-r7-pin",
                    "--cargo-tree",
                    str(ws["cargo_tree"]),
                    "--verify-single-core",
                    "--check-anti-fallback",
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(ok_proc.returncode, 0, msg=ok_proc.stdout + ok_proc.stderr)
            self.assertTrue(json.loads(ok_proc.stdout)["ok"])

            # Introduce game rule leak and expect exit code 1.
            _write(r7 / "crates/physics/src/lib.rs", "pub const BARRACKS_HP: i32 = 550;\n")
            bad_proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(R7_DIR / "audit_independence.py"),
                    "--engine-root",
                    str(r7),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(bad_proc.returncode, 1)
            payload = json.loads(bad_proc.stdout)
            self.assertFalse(payload["ok"])
            self.assertTrue(any(f["rule"] == "game_rule_leak" for f in payload["findings"]))


class TestAuditReplayDiff(unittest.TestCase):
    def test_clean_csv_and_jsonl_cross_process_diff(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            csv_text = SIMIVO_CSV_HEADER + "\n" + "\n".join(_make_csv_rows(5)) + "\n"
            a = _write(root / "rec.csv", csv_text)
            b = _write(root / "rep.csv", csv_text)
            ma = _write(root / "a.run.json", json.dumps({"pid": 1001, "exit": 0}))
            mb = _write(root / "b.run.json", json.dumps({"pid": 1002, "exit": 0}))
            res_csv = rdiff.compare_traces(a, b, run_meta_a=ma, run_meta_b=mb)
            self.assertTrue(res_csv["ok"], msg=json.dumps(res_csv, indent=2))
            self.assertEqual(res_csv["common_prefix_len"], 5)
            self.assertEqual(res_csv["trailing_extra_a"], 0)
            self.assertEqual(res_csv["trailing_extra_b"], 0)
            self.assertIsNone(res_csv["first_divergence"])

            tape_bytes, _ = _make_ember_tape(_sample_ember_rows(4))
            ja = _write(root / "run1/tape.jsonl", tape_bytes)
            jb = _write(root / "run2/tape.jsonl", tape_bytes)
            res_jsonl = rdiff.compare_traces(ja, jb)
            self.assertTrue(res_jsonl["ok"], msg=json.dumps(res_jsonl, indent=2))
            self.assertEqual(res_jsonl["common_prefix_len"], 4)

    def test_negative_middle_step_mutation_with_identical_final_hash(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows_a = _make_csv_rows(5)
            rows_b = list(rows_a)
            # Mutate step 3 (middle row) while step 5 (final row & state_hash) stays IDENTICAL.
            rows_b[2] = rows_b[2].replace("0000000000000003", "deadbeef00000003")
            self.assertEqual(rows_a[-1], rows_b[-1])
            a = _write(root / "a.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_a) + "\n")
            b = _write(root / "b.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_b) + "\n")
            res = rdiff.compare_traces(a, b)
            self.assertFalse(res["ok"])
            div = res["first_divergence"]
            self.assertIsNotNone(div)
            assert div is not None
            self.assertEqual(div["row_index"], 2)
            self.assertEqual(div["step"], 3)
            self.assertEqual(div["tick"], 3)
            self.assertEqual(div["generation"], 1)
            self.assertEqual(div["field"], "state_hash")
            self.assertEqual(div["value_a"], "0000000000000003")
            self.assertEqual(div["value_b"], "deadbeef00000003")
            self.assertEqual(res["common_prefix_len"], 2)

            # JSONL middle-frame mutation with identical final hash.
            jrows_a = _sample_ember_rows(5)
            jrows_b = _sample_ember_rows(5)
            jrows_b[2]["credits"] = [999, 650]
            self.assertEqual(jrows_a[-1]["hash"], jrows_b[-1]["hash"])
            tb_a, _ = _make_ember_tape(jrows_a)
            tb_b, _ = _make_ember_tape(jrows_b)
            ja = _write(root / "a.jsonl", tb_a)
            jb = _write(root / "b.jsonl", tb_b)
            jres = rdiff.compare_traces(ja, jb)
            self.assertFalse(jres["ok"])
            jdiv = jres["first_divergence"]
            assert jdiv is not None
            self.assertEqual(jdiv["row_index"], 2)
            self.assertEqual(jdiv["tick"], 2)
            self.assertEqual(jdiv["field"], "credits[0]")
            self.assertEqual(jres["common_prefix_len"], 2)

    def test_negative_length_mismatch_empty_trace_and_same_pid(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows_4 = _make_csv_rows(4)
            rows_5 = _make_csv_rows(5)
            a = _write(root / "short.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_4) + "\n")
            b = _write(root / "long.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_5) + "\n")
            res_len = rdiff.compare_traces(a, b)
            self.assertFalse(res_len["ok"])
            self.assertEqual(res_len["common_prefix_len"], 4)
            self.assertEqual(res_len["trailing_extra_a"], 0)
            self.assertEqual(res_len["trailing_extra_b"], 1)
            self.assertTrue(any(v["rule"] == "length_mismatch" for v in res_len["violations"]))

            # Header-only empty CSV trace MUST fail.
            empty_a = _write(root / "empty_a.csv", SIMIVO_CSV_HEADER + "\n")
            empty_b = _write(root / "empty_b.csv", SIMIVO_CSV_HEADER + "\n")
            res_empty = rdiff.compare_traces(empty_a, empty_b)
            self.assertFalse(res_empty["ok"])
            self.assertTrue(any(v["rule"] == "empty_trace" for v in res_empty["violations"]))

            # Same PID in run metadata MUST fail.
            c = _write(root / "same_a.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_4) + "\n")
            d = _write(root / "same_b.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows_4) + "\n")
            m1 = _write(root / "m1.json", json.dumps({"pid": 4242, "exit": 0}))
            m2 = _write(root / "m2.json", json.dumps({"pid": 4242, "exit": 0}))
            res_pid = rdiff.compare_traces(c, d, run_meta_a=m1, run_meta_b=m2)
            self.assertFalse(res_pid["ok"])
            self.assertTrue(any(v["rule"] == "same_process_pid" for v in res_pid["violations"]))

    def test_simivo_replay_clean_and_anti_tamper_negatives(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = _make_csv_rows(5)
            csv_path = _write(root / "trace.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(rows) + "\n")

            # Clean V1, V2, and V3 archives pass.
            v1_path = _write(root / "v1.rec", _make_simivo_archive(rows, magic="SIMIVO-REPLAY/1", rules=None))
            v2_path = _write(root / "v2.rec", _make_simivo_archive(rows, magic="SIMIVO-REPLAY/2", rules="simivo-r5-regroup"))
            v3_path = _write(root / "v3.rec", _make_simivo_archive(rows, magic="SIMIVO-REPLAY/3", rules="simivo-r7-nav"))
            self.assertTrue(rdiff.audit_simivo_replay(v1_path, trace_csv_path=csv_path)["ok"])
            self.assertTrue(rdiff.audit_simivo_replay(v2_path, trace_csv_path=csv_path)["ok"])
            self.assertTrue(
                rdiff.audit_simivo_replay(
                    v3_path,
                    trace_csv_path=csv_path,
                    allowed_rules_by_version={1: None, 2: {"simivo-r5-regroup"}, 3: {"simivo-r7-nav"}},
                )["ok"]
            )

            # Negative 1: Middle frame mutated in CSV while final row stays identical.
            tampered_rows = list(rows)
            tampered_rows[2] = tampered_rows[2].replace("0000000000000003", "ffffffffffffffff")
            tampered_csv = _write(root / "tampered.csv", SIMIVO_CSV_HEADER + "\n" + "\n".join(tampered_rows) + "\n")
            res_mid = rdiff.audit_simivo_replay(v2_path, trace_csv_path=tampered_csv)
            self.assertFalse(res_mid["ok"])
            self.assertTrue(any(v["rule"] == "frame_digest_mismatch" and v["detail"]["step"] == 3 for v in res_mid["violations"]))

            # Negative 2: V1 archive relabeled to SIMIVO-REPLAY/2 + rules="simivo-r5-regroup" with recomputed END!
            _, v1_data, _, _ = v1_path.read_bytes().split(b"\n")
            v1_obj = json.loads(v1_data)
            v1_obj["rules"] = "simivo-r5-regroup"
            relabel_payload = json.dumps(v1_obj, separators=(",", ":")).encode("utf-8")
            relabel_bytes = (
                b"SIMIVO-REPLAY/2\n"
                + relabel_payload
                + f"\nEND {rdiff.fnv1a64(relabel_payload):016x}\n".encode("utf-8")
            )
            relabel_path = _write(root / "relabel-v1-as-v2.rec", relabel_bytes)
            res_relabel = rdiff.audit_simivo_replay(relabel_path, trace_csv_path=csv_path)
            self.assertFalse(res_relabel["ok"])
            self.assertTrue(any(v["rule"] == "relabel_header_or_rules_detected" for v in res_relabel["violations"]))

            # Negative 3: V1 archive with explicit JSON `"rules": null` MUST fail.
            v1_null_obj = json.loads(v1_data)
            v1_null_obj["rules"] = None
            null_payload = json.dumps(v1_null_obj, separators=(",", ":")).encode("utf-8")
            v1_null_path = _write(
                root / "v1-null.rec",
                b"SIMIVO-REPLAY/1\n" + null_payload + f"\nEND {rdiff.fnv1a64(null_payload):016x}\n".encode("utf-8"),
            )
            res_null = rdiff.audit_simivo_replay(v1_null_path, trace_csv_path=csv_path)
            self.assertFalse(res_null["ok"])
            self.assertTrue(any(v["rule"] == "invalid_rules_for_version" for v in res_null["violations"]))

            # Negative 4: Truncated archive & trailing garbage.
            trunc_path = _write(root / "trunc.rec", v2_path.read_bytes()[:-18])
            res_trunc = rdiff.audit_simivo_replay(trunc_path, trace_csv_path=csv_path)
            self.assertFalse(res_trunc["ok"])
            self.assertTrue(any(v["rule"] == "truncated_archive" for v in res_trunc["violations"]))

            trail_path = _write(root / "trail.rec", v2_path.read_bytes() + b"EXTRA")
            res_trail = rdiff.audit_simivo_replay(trail_path, trace_csv_path=csv_path)
            self.assertFalse(res_trail["ok"])
            self.assertTrue(any(v["rule"] == "trailing_data" for v in res_trail["violations"]))

    def test_ember_r7_versioning_and_r6_relabel_rejection(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = _sample_ember_rows(4)

            # Clean R7 tape + summary passes strict ember_r7 audit.
            r7_bytes, r7_summary = _make_ember_tape(
                rows,
                fmt=rdiff.EMBER_R7_FORMAT,
                version=1,
                rules=rdiff.EMBER_R7_RULES,
                include_frame_digest=True,
            )
            r7_tape_p = _write(root / "r7/tape.jsonl", r7_bytes)
            r7_sum_p = _write(root / "r7/summary.json", json.dumps(r7_summary) + "\n")
            ok_res = rdiff.audit_ember_r7_tape(r7_tape_p, summary_path=r7_sum_p)
            self.assertTrue(ok_res["ok"], msg=json.dumps(ok_res, indent=2))

            # Negative 1: Legacy R6 "ember-basin" tape passed as R7 MUST be strictly rejected.
            r6_bytes, r6_summary = _make_ember_tape(
                rows,
                fmt=rdiff.EMBER_R6_FORMAT,
                version=1,
                rules=None,
                include_frame_digest=True,
            )
            r6_tape_p = _write(root / "r6/tape.jsonl", r6_bytes)
            r6_sum_p = _write(root / "r6/summary.json", json.dumps(r6_summary) + "\n")
            res_r6_as_r7 = rdiff.audit_ember_r7_tape(r6_tape_p, summary_path=r6_sum_p)
            self.assertFalse(res_r6_as_r7["ok"])
            self.assertTrue(any(v["rule"] == "r6_r7_format_mixing_or_relabel" for v in res_r6_as_r7["violations"]))

            # Negative 2: R6 tape header relabeled to R7 format+rules with recomputed footer checksum
            # (frame_digest still binds R6 -> caught as r6_r7_format_mixing_or_relabel).
            r6_lines = r6_bytes.splitlines()
            relabel_hdr = json.loads(r6_lines[0])
            relabel_hdr["format"] = rdiff.EMBER_R7_FORMAT
            relabel_hdr["rules"] = rdiff.EMBER_R7_RULES
            new_hdr_line = (json.dumps(relabel_hdr, separators=(",", ":")) + "\n").encode("utf-8")
            body_lines = [ln + b"\n" for ln in r6_lines[1:-1]]
            cs = rdiff.fnv1a64(new_hdr_line, rdiff.FNV_OFFSET)
            for bl in body_lines:
                cs = rdiff.fnv1a64(bl, cs)
            new_footer = (json.dumps({"end": len(body_lines), "checksum": f"{cs:016x}"}, separators=(",", ":")) + "\n").encode("utf-8")
            relabeled_p = _write(root / "relabeled/tape.jsonl", new_hdr_line + b"".join(body_lines) + new_footer)
            res_relabel = rdiff.audit_ember_r7_tape(relabeled_p)
            self.assertFalse(res_relabel["ok"])
            self.assertTrue(any(v["rule"] == "r6_r7_format_mixing_or_relabel" for v in res_relabel["violations"]))

            # Negative 3: Comparing R6 trace vs R7 trace flags r6_r7_format_mixing_or_relabel.
            mix_diff = rdiff.compare_traces(r6_tape_p, r7_tape_p)
            self.assertFalse(mix_diff["ok"])
            self.assertTrue(any(v["rule"] == "r6_r7_format_mixing_or_relabel" for v in mix_diff["violations"]))

            # Negative 4: Truncated JSONL tape (missing footer).
            trunc_bytes, _ = _make_ember_tape(rows, include_footer=False)
            trunc_p = _write(root / "trunc/tape.jsonl", trunc_bytes)
            res_trunc = rdiff.audit_ember_r7_tape(trunc_p)
            self.assertFalse(res_trunc["ok"])
            self.assertTrue(any(v["rule"] == "truncated_archive" for v in res_trunc["violations"]))

    def test_negative_stale_generation_and_reused_or_dead_id_receipts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            gen1_unit = (1 << 32) | 2
            gen2_unit = (2 << 32) | 2
            gen1_new_job = (1 << 32) | 99

            # Negative 1: Stale generation command / ID accepted as ok:true across generation 1 -> 2,
            # plus dead ID accepted as ok:true, plus duplicate allocated ID.
            bad_rows = [
                {
                    "tick": 0,
                    "generation": 1,
                    "west": [{"op": "train", "building": (1 << 32) | 1, "kind": "engineer"}],
                    "east": [],
                    "receipts": [[{"index": 0, "ok": True, "error": None, "id": gen1_new_job}], []],
                    "hq_hp": [1400, 1400],
                    "credits": [560, 650],
                    "events": [{"tick": 1, "kind": "death", "team": 0, "id": gen1_unit, "pos": {"x": 7, "y": 18}, "amount": 0, "source": None}],
                    "outcome": "running",
                    "hash": "0000000000000001",
                },
                {
                    "tick": 1,
                    "generation": 1,
                    "west": [
                        {"op": "move", "units": [gen1_unit], "to": {"x": 10, "y": 10}},
                        {"op": "train", "building": (1 << 32) | 1, "kind": "engineer"},
                    ],
                    "east": [],
                    "receipts": [
                        [
                            {"index": 0, "ok": True, "error": None, "id": None},
                            {"index": 1, "ok": True, "error": None, "id": gen1_new_job},
                        ],
                        [],
                    ],
                    "hq_hp": [1400, 1400],
                    "credits": [470, 650],
                    "events": [],
                    "outcome": "running",
                    "hash": "0000000000000002",
                },
                {
                    "tick": 0,
                    "generation": 2,
                    "west": [{"op": "move", "units": [gen1_unit], "to": {"x": 12, "y": 10}}],
                    "east": [],
                    "receipts": [[{"index": 0, "ok": True, "error": None, "id": None}], []],
                    "hq_hp": [1400, 1400],
                    "credits": [650, 650],
                    "events": [],
                    "outcome": "running",
                    "hash": "0000000000000003",
                },
            ]
            bad_tape, _ = _make_ember_tape(bad_rows, limit=10)
            bad_tape_p = _write(root / "bad-receipts.jsonl", bad_tape)
            res = rdiff.audit_receipts(bad_tape_p)
            self.assertFalse(res["ok"])
            rules = {v["rule"] for v in res["violations"]}
            self.assertIn("stale_or_dead_id_accepted", rules)
            self.assertIn("reused_allocated_id", rules)
            self.assertIn("stale_generation_id_accepted", rules)

            # Negative 2: Host exchange log accepting stale generation request AND incompatible VisibleView.version.
            exchange_lines = [
                json.dumps([
                    {"steps": 0, "reset": False, "generation": 1, "commands": []},
                    {"error": None, "receipts": [], "view": {"version": 1, "generation": 1, "actors": [], "events": []}},
                ]),
                json.dumps([
                    {"steps": 0, "reset": True, "generation": 1, "commands": []},
                    {"error": None, "receipts": [], "view": {"version": 1, "generation": 2, "actors": [{"id": gen2_unit}], "events": []}},
                ]),
                # Stale generation=1 command accepted during generation=2 + incompatible VisibleView.version=2!
                json.dumps([
                    {"steps": 1, "reset": False, "generation": 1, "commands": [{"op": "move", "units": [gen2_unit], "to": {"x": 8, "y": 8}}]},
                    {
                        "error": None,
                        "receipts": [{"index": 0, "ok": True, "error": None, "id": None}],
                        "view": {"version": 2, "generation": 2, "actors": [{"id": gen2_unit}], "events": []},
                    },
                ]),
            ]
            ex_p = _write(root / "exchange.jsonl", "\n".join(exchange_lines) + "\n")
            ex_res = rdiff.audit_receipts(ex_p, expected_view_version=1)
            self.assertFalse(ex_res["ok"])
            ex_rules = {v["rule"] for v in ex_res["violations"]}
            self.assertIn("stale_generation_command_accepted", ex_rules)
            self.assertIn("incompatible_visible_view_version", ex_rules)

            # Clean exchange log with proper rejection of stale generation=1 -> PASS.
            clean_exchange = [
                json.dumps([
                    {"steps": 0, "reset": False, "generation": 1, "commands": []},
                    {"error": None, "receipts": [], "view": {"version": 1, "generation": 1, "actors": [], "events": []}},
                ]),
                json.dumps([
                    {"steps": 0, "reset": True, "generation": 1, "commands": []},
                    {"error": None, "receipts": [], "view": {"version": 1, "generation": 2, "actors": [{"id": gen2_unit}], "events": []}},
                ]),
                json.dumps([
                    {"steps": 1, "reset": False, "generation": 1, "commands": [{"op": "move", "units": [gen1_unit], "to": {"x": 8, "y": 8}}]},
                    {
                        "error": "stale_generation",
                        "receipts": [],
                        "view": {"version": 1, "generation": 2, "actors": [{"id": gen2_unit}], "events": []},
                    },
                ]),
            ]
            clean_ex_p = _write(root / "clean-exchange.jsonl", "\n".join(clean_exchange) + "\n")
            self.assertTrue(rdiff.audit_receipts(clean_ex_p, expected_view_version=1)["ok"])

    def test_r5_r6_evidence_manifest_clean_and_tamper_negatives(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            r5_rec = _write(root / "r5/world.rec", b"SIMIVO-REPLAY/2\n{}\nEND 0000000000000000\n")
            r6_tape = _write(root / "r6/tape.jsonl", b'{"format":"ember-basin","version":1}\n')
            manifest = rdiff.build_evidence_manifest([r5_rec, r6_tape], base_dir=root, round_tag="R5-R6")
            mf_path = _write(root / "baselines.json", json.dumps(manifest, indent=2) + "\n")

            clean = rdiff.verify_evidence_manifest(mf_path, base_dir=root)
            self.assertTrue(clean["ok"], msg=json.dumps(clean, indent=2))
            self.assertEqual(clean["verified_count"], 2)

            # 1-byte tamper in frozen R6 tape MUST fail.
            _write(r6_tape, b'{"format":"ember-basin","version":2}\n')
            tampered = rdiff.verify_evidence_manifest(mf_path, base_dir=root)
            self.assertFalse(tampered["ok"])
            self.assertTrue(any(v["rule"] == "evidence_hash_mismatch" for v in tampered["violations"]))

            # Deleted frozen R5 archive MUST fail.
            r5_rec.unlink()
            missing = rdiff.verify_evidence_manifest(mf_path, base_dir=root)
            self.assertFalse(missing["ok"])
            self.assertTrue(any(v["rule"] == "evidence_missing" for v in missing["violations"]))

            # Empty manifest MUST fail.
            empty_mf = _write(root / "empty-mf.json", json.dumps({"files": []}))
            empty_res = rdiff.verify_evidence_manifest(empty_mf, base_dir=root)
            self.assertFalse(empty_res["ok"])
            self.assertTrue(any(v["rule"] == "empty_manifest" for v in empty_res["violations"]))

    def test_cli_replay_diff_exit_codes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = _sample_ember_rows(4)
            r7_bytes, r7_summary = _make_ember_tape(rows, include_frame_digest=True)
            t1 = _write(root / "p1/tape.jsonl", r7_bytes)
            t2 = _write(root / "p2/tape.jsonl", r7_bytes)
            s1 = _write(root / "p1/summary.json", json.dumps(r7_summary) + "\n")

            ok_proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(R7_DIR / "audit_replay_diff.py"),
                    "--trace-a",
                    str(t1),
                    "--trace-b",
                    str(t2),
                    "--jsonl-tape",
                    str(t1),
                    "--jsonl-summary",
                    str(s1),
                    "--ember-r7",
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(ok_proc.returncode, 0, msg=ok_proc.stdout + ok_proc.stderr)
            self.assertTrue(json.loads(ok_proc.stdout)["ok"])

            # Mutate middle frame of t2 while preserving final hash -> exit code 1.
            rows_mut = _sample_ember_rows(4)
            rows_mut[1]["hq_hp"] = [1400, 1234]
            t2_mut_bytes, _ = _make_ember_tape(rows_mut, include_frame_digest=True)
            t2_mut = _write(root / "p2-mut/tape.jsonl", t2_mut_bytes)
            bad_proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(R7_DIR / "audit_replay_diff.py"),
                    "--trace-a",
                    str(t1),
                    "--trace-b",
                    str(t2_mut),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(bad_proc.returncode, 1)
            payload = json.loads(bad_proc.stdout)
            self.assertFalse(payload["ok"])
            self.assertEqual(payload["checks"]["trace_diff"]["first_divergence"]["tick"], 1)
            self.assertEqual(payload["checks"]["trace_diff"]["first_divergence"]["field"], "hq_hp[1]")


if __name__ == "__main__":
    unittest.main()
