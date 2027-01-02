#!/usr/bin/env python3
"""Simivo R8 offline Bevy reuse, pure-simulation isolation, license, dual-consumer, and independence auditor.

Pure Python 3 standard library (3.11+). Completely offline — never invokes `cargo`.
Usable both as a CLI tool (emitting structured JSON and exiting non-zero on any finding)
and as an importable Python module.

Checks enforced:
  1. Single embedded Bevy: inspects root Cargo.toml, crates/*/Cargo.toml, vendor/bevy/**/Cargo.toml,
     Cargo.lock, and optional `cargo tree` outputs (`--tree-all`, `--tree-no-default`, `--tree-native`).
     Fails if ANY `bevy` / `bevy_*` / `bevy-*` crate comes from crates.io, a git URL, an external path
     outside `vendor/bevy`, or resolves to >1 version/copy.
  2. Upstream licenses & attribution preserved: checks required files inside `vendor/bevy/`
     (`LICENSE-MIT`, `LICENSE-APACHE`, `CREDITS.md`, `THIRD_PARTY_NOTICES.txt`,
     `third_party/bevy_mikktspace/README.md`) and root `BEVY.md` exist and are non-empty.
  3. Pure simulation isolation: verifies `--no-default-features` dependency trees (and static
     no-default-features manifest closure) contain ZERO window/GPU/audio hardware crates
     (`wgpu`, `simivo-gpu`, `winit`, `bevy_window`, `bevy_winit`, `bevy_render`, `bevy_audio`,
     `cpal`, `rodio`, `kira`, `symphonia`, `coreaudio-rs`, `alsa`, `minifb`, `objc2-app-kit`).
     Also verifies `--tree-native` contains zero Bevy or hardware crates.
  4. Dual-gameplay same-API verification (`--dual-consumer CRATE:CONSUMER_A:CONSUMER_B`): verifies
     both distinct consumers declare the public crate in `[dependencies]` (not dev-only) and
     genuinely invoke public symbols in production `src/` (not comment-only, not `use ... as _`,
     not unused import / pure re-export, not `#[cfg(test)]`-only).
  5. Zero Rusted Warfare references/dependencies and zero game-specific rules leaked into ANY
     generic engine crate (automatically covering all existing and newly added R8 crates).
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import fnmatch
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tomllib
from typing import Any, Iterable, Mapping, Sequence

SCHEMA_VERSION = "r8-bevy-isolation-audit/1"

HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

REQUIRED_VENDOR_BEVY_CRATES: tuple[str, ...] = (
    "bevy",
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
    "bevy_mikktspace",
)

R8_PURE_SIM_CRATES: dict[str, dict[str, Any]] = {
    "simivo-physics": {
        "dir": "crates/physics",
        "allowed_normal_deps": frozenset({"serde"}),
    },
    "simivo-scene": {
        "dir": "crates/scene",
        "allowed_normal_deps": frozenset({"serde"}),
    },
    "simivo-save": {
        "dir": "crates/save",
        "allowed_normal_deps": frozenset({"serde", "serde_json"}),
    },
    "simivo-media": {
        "dir": "crates/media",
        "allowed_normal_deps": frozenset({"serde"}),
    },
}

ZERO_CORE_ENGINE_CRATES: frozenset[str] = frozenset({
    "simivo-navigation",
    "simivo-physics",
    "simivo-ai",
    "simivo-scene",
    "simivo-save",
    "simivo-media",
})

# Generic engine crates allowed to hold Bevy adapter dependencies: ONLY `crates/bevy` (`simivo-bevy`)
# plus legacy scene crate `crates/city` (which is excluded from generic engine crates anyway).
ALLOWED_BEVY_ADAPTER_CRATE_DIRS: frozenset[str] = frozenset({
    "bevy",
    "city",
})

REQUIRED_LICENSE_FILES: tuple[str, ...] = (
    "BEVY.md",
    "vendor/bevy/LICENSE-MIT",
    "vendor/bevy/LICENSE-APACHE",
    "vendor/bevy/CREDITS.md",
    "vendor/bevy/THIRD_PARTY_NOTICES.txt",
    "vendor/bevy/third_party/bevy_mikktspace/README.md",
)

FORBIDDEN_PURE_SIM_CRATES: frozenset[str] = frozenset({
    "wgpu",
    "simivo-gpu",
    "winit",
    "bevy_window",
    "bevy_winit",
    "bevy_render",
    "bevy_audio",
    "cpal",
    "rodio",
    "kira",
    "symphonia",
    "coreaudio-rs",
    "alsa",
    "minifb",
    "objc2-app-kit",
})

FORBIDDEN_PURE_SIM_PREFIXES: tuple[str, ...] = (
    "wgpu-",
    "symphonia-",
    "coreaudio-",
    "alsa-",
)

DEFAULT_RW_ALLOWLIST: tuple[str, ...] = (
    "AGENTS.md",
    "docs/**",
    "tests/r7/**",
    "tests/r8/**",
)

DEFAULT_SCENE_CRATES: frozenset[str] = frozenset({
    "battle",
    "city",
    "sandbox",
    "scenes",
    "playground",
})

SKIP_DIRS: frozenset[str] = frozenset({
    ".git",
    "target",
    "vendor",
    "__pycache__",
    ".mypy_cache",
    ".pytest_cache",
    "node_modules",
})

RW_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("rusted_warfare", re.compile(r"rusted[\s_-]*warfare", re.IGNORECASE)),
    ("rusted_warfare_zh", re.compile(r"铁锈战争")),
    ("corroding_games", re.compile(r"corroding[\s_.-]*games", re.IGNORECASE)),
    ("rw_prefixed_crate_or_id", re.compile(r"\brw[-_](?:rust|units|bridge|adapter|assets|data|compat)\b", re.IGNORECASE)),
    ("simivo_rw", re.compile(r"\bsimivo[-_]rw\b", re.IGNORECASE)),
)

GAME_TERMS_STRICT_ALL: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("EmberBasin", re.compile(r"\bember[\s_-]*basin\b", re.IGNORECASE)),
    ("ember_match", re.compile(r"\bember[-_]match\b", re.IGNORECASE)),
    ("ember_ai", re.compile(r"\bember[-_]ai\b", re.IGNORECASE)),
    ("ember_host", re.compile(r"\bember[-_]host\b", re.IGNORECASE)),
    ("Barracks", re.compile(r"\bbarracks\b", re.IGNORECASE)),
    ("Artillery", re.compile(r"\bartillery\b", re.IGNORECASE)),
    ("AntiArmor", re.compile(r"\banti[\s_-]*armor\b", re.IGNORECASE)),
    ("Turret", re.compile(r"\bturret\b", re.IGNORECASE)),
)

GAME_SINGLE_TOKENS: frozenset[str] = frozenset({
    "barracks",
    "artillery",
    "hq",
    "credits",
    "mine",
    "ore",
    "rifle",
    "engineer",
    "turret",
})

GAME_TOKEN_PAIRS: frozenset[tuple[str, str]] = frozenset({
    ("ember", "basin"),
    ("ember", "match"),
    ("ember", "ai"),
    ("ember", "host"),
    ("anti", "armor"),
})

GAME_STRING_LITERAL_RE = re.compile(
    r"\b(ember[\s_-]*basin|ember[-_](?:match|ai|host)|barracks|artillery|hq|credits|mine|ore|rifle|anti[\s_-]*armor|engineer|turret)\b",
    re.IGNORECASE,
)

IDENT_RE = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\b")
TOKEN_SPLIT_RE = re.compile(r"[A-Z]+(?=[A-Z][a-z]|\b)|[A-Z]?[a-z]+|[0-9]+")

CARGO_TREE_LINE_RE = re.compile(
    r"^(?P<prefix>[\s│├└─|`\\+-]*)(?P<name>[A-Za-z0-9_-]+)\s+v(?P<version>\S+)(?:\s+(?P<rest>.*))?$"
)
PAREN_GROUP_RE = re.compile(r"\(([^()]+)\)")


@dataclass
class Finding:
    rule: str
    severity: str
    path: str
    line: int | None
    message: str
    detail: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def is_bevy_crate(name: str) -> bool:
    return name == "bevy" or name.startswith(("bevy_", "bevy-"))


def is_forbidden_pure_sim_crate(name: str) -> bool:
    return name in FORBIDDEN_PURE_SIM_CRATES or name.startswith(FORBIDDEN_PURE_SIM_PREFIXES)


def _is_binary_bytes(sample: bytes) -> bool:
    return b"\x00" in sample


def _read_text_if_not_binary(path: Path) -> str | None:
    try:
        raw = path.read_bytes()
    except OSError:
        return None
    if _is_binary_bytes(raw[:8192]):
        return None
    return raw.decode("utf-8", errors="replace")


def _rel_posix(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        return path.as_posix()


def _matches_any_glob(rel_posix: str, patterns: Sequence[str]) -> bool:
    for pat in patterns:
        norm = pat.strip().lstrip("./")
        if not norm:
            continue
        if norm.endswith("/**"):
            prefix = norm[:-3].rstrip("/")
            if rel_posix == prefix or rel_posix.startswith(prefix + "/"):
                return True
        if fnmatch.fnmatch(rel_posix, norm):
            return True
    return False


def _is_hard_forbidden_rw_path(rel_posix: str) -> bool:
    parts = Path(rel_posix).parts
    if not parts:
        return False
    if parts[0] in ("crates", "src"):
        return True
    if parts[-1] in ("Cargo.toml", "Cargo.lock"):
        return True
    return False


def _iter_dependency_tables(manifest_data: dict[str, Any]) -> Iterable[tuple[str, str, Any]]:
    for section in ("dependencies", "build-dependencies", "dev-dependencies"):
        for dep_key, spec in manifest_data.get(section, {}).items():
            yield section, dep_key, spec
    for target_cfg, target_table in manifest_data.get("target", {}).items():
        if not isinstance(target_table, dict):
            continue
        for section in ("dependencies", "build-dependencies", "dev-dependencies"):
            for dep_key, spec in target_table.get(section, {}).items():
                yield f"target.{target_cfg}.{section}", dep_key, spec
    ws = manifest_data.get("workspace", {})
    if isinstance(ws, dict):
        for dep_key, spec in ws.get("dependencies", {}).items():
            yield "workspace.dependencies", dep_key, spec


def _iter_non_optional_normal_deps(manifest_data: dict[str, Any]) -> Iterable[tuple[str, str, Any]]:
    """Yield (section, dep_key, spec) for non-optional normal and build dependencies only."""
    for section in ("dependencies", "build-dependencies"):
        for dep_key, spec in manifest_data.get(section, {}).items():
            if isinstance(spec, dict) and spec.get("optional", False):
                continue
            yield section, dep_key, spec
    for target_cfg, target_table in manifest_data.get("target", {}).items():
        if not isinstance(target_table, dict):
            continue
        for section in ("dependencies", "build-dependencies"):
            for dep_key, spec in target_table.get(section, {}).items():
                if isinstance(spec, dict) and spec.get("optional", False):
                    continue
                yield f"target.{target_cfg}.{section}", dep_key, spec


def _resolve_workspace_dep(
    alias: str,
    spec: Any,
    *,
    manifest_dir: Path,
    workspace_root: Path,
    workspace_data: dict[str, Any],
) -> tuple[dict[str, Any], Path, str | None]:
    """Resolve a dependency entry (handling `workspace = true`), returning (resolved_spec, base_dir, error)."""
    if isinstance(spec, str):
        return {"version": spec}, manifest_dir, None
    if not isinstance(spec, dict):
        return {}, manifest_dir, f"Unexpected dependency spec type for '{alias}'"
    if spec.get("workspace"):
        ws_deps = workspace_data.get("workspace", {}).get("dependencies", {})
        if alias not in ws_deps:
            return dict(spec), workspace_root, f"Workspace dependency '{alias}' not found in {workspace_root / 'Cargo.toml'}"
        ws_spec = ws_deps[alias]
        merged = {"version": ws_spec} if isinstance(ws_spec, str) else dict(ws_spec)
        # Merge non-workspace overrides (e.g. optional, features, default-features) while preserving path/git/package.
        for k, v in spec.items():
            if k != "workspace" and k not in merged:
                merged[k] = v
        return merged, workspace_root, None
    return dict(spec), manifest_dir, None


def parse_cargo_tree_text(text: str) -> list[dict[str, Any]]:
    """Parse `cargo tree` output (tree-art or `--prefix none`) with section & ancestor hierarchy."""
    entries: list[dict[str, Any]] = []
    stack: list[tuple[int, dict[str, Any]]] = []
    section = "normal"
    for lineno, raw_line in enumerate(text.splitlines(), 1):
        stripped = raw_line.strip()
        if not stripped:
            continue
        if "[build-dependencies]" in stripped:
            section = "build"
            continue
        if "[dev-dependencies]" in stripped:
            section = "dev"
            continue
        m = CARGO_TREE_LINE_RE.match(raw_line)
        if not m:
            continue
        prefix = m.group("prefix") or ""
        depth = len(prefix)
        while stack and stack[-1][0] >= depth:
            stack.pop()
        if not stack:
            section = "normal"
        ancestors = [item["name"] for _, item in stack]
        parent = stack[-1][1]["name"] if stack else None
        rest = (m.group("rest") or "").strip()
        local_path: str | None = None
        git_url: str | None = None
        is_dedup = False
        is_proc_macro = False
        for group in PAREN_GROUP_RE.findall(rest):
            g = group.strip()
            if g == "*":
                is_dedup = True
            elif g == "proc-macro":
                is_proc_macro = True
            elif g.startswith("git+") or "://" in g:
                git_url = g
            elif g.startswith("/") or g.startswith(".") or "\\" in g or ":" in g:
                local_path = g
        entry = {
            "line": lineno,
            "depth": depth,
            "parent": parent,
            "ancestors": ancestors,
            "name": m.group("name"),
            "version": m.group("version"),
            "section": section,
            "local_path": local_path,
            "git_url": git_url,
            "dedup": is_dedup,
            "proc_macro": is_proc_macro,
            "raw": stripped,
        }
        entries.append(entry)
        stack.append((depth, entry))
    return entries


def _discover_vendor_bevy_packages(
    engine_root: Path,
    findings: list[Finding],
) -> tuple[dict[str, Path], dict[Path, dict[str, Any]]]:
    """Discover all vendored packages inside engine_root/vendor/bevy."""
    vendor_root = engine_root / "vendor" / "bevy"
    by_name: dict[str, Path] = {}
    parsed: dict[Path, dict[str, Any]] = {}

    if not vendor_root.is_dir():
        findings.append(Finding(
            rule="bevy_vendor_missing",
            severity="error",
            path=str(vendor_root),
            line=None,
            message=f"Embedded Bevy directory missing: {vendor_root}",
            detail={},
        ))
        return by_name, parsed

    manifest_paths = sorted({
        *( [vendor_root / "Cargo.toml"] if (vendor_root / "Cargo.toml").is_file() else [] ),
        *vendor_root.glob("crates/**/Cargo.toml"),
        *vendor_root.glob("third_party/**/Cargo.toml"),
    })
    if not manifest_paths:
        findings.append(Finding(
            rule="bevy_vendor_empty",
            severity="error",
            path=str(vendor_root),
            line=None,
            message=f"No Cargo.toml manifests found under {vendor_root}",
            detail={},
        ))
        return by_name, parsed

    for mpath in manifest_paths:
        resolved = mpath.resolve()
        raw = _read_text_if_not_binary(resolved)
        if raw is None:
            findings.append(Finding(
                rule="bevy_manifest_unreadable",
                severity="error",
                path=_rel_posix(resolved, engine_root),
                line=None,
                message=f"Unable to read vendored manifest: {resolved}",
                detail={},
            ))
            continue
        try:
            data = tomllib.loads(raw)
        except tomllib.TOMLDecodeError as exc:
            findings.append(Finding(
                rule="bevy_manifest_parse_error",
                severity="error",
                path=_rel_posix(resolved, engine_root),
                line=None,
                message=f"Invalid TOML in vendored manifest: {exc}",
                detail={},
            ))
            continue
        parsed[resolved] = data
        pkg_name = data.get("package", {}).get("name")
        if not pkg_name:
            continue
        if pkg_name in by_name:
            findings.append(Finding(
                rule="bevy_vendor_duplicate_package",
                severity="error",
                path=_rel_posix(resolved, engine_root),
                line=None,
                message=f"Duplicate package '{pkg_name}' inside vendor/bevy",
                detail={"package": pkg_name, "first": str(by_name[pkg_name]), "second": str(resolved)},
            ))
        else:
            by_name[pkg_name] = resolved

    for required in REQUIRED_VENDOR_BEVY_CRATES:
        if required not in by_name:
            findings.append(Finding(
                rule="bevy_vendor_missing_core_crate",
                severity="error",
                path=_rel_posix(vendor_root, engine_root),
                line=None,
                message=f"Required embedded crate '{required}' missing from vendor/bevy",
                detail={"missing_crate": required},
            ))

    return by_name, parsed


def _discover_engine_manifests(engine_root: Path, root_data: dict[str, Any]) -> list[Path]:
    """Return engine root Cargo.toml plus all workspace crate Cargo.toml manifests."""
    root_manifest = (engine_root / "Cargo.toml").resolve()
    excludes = [str(e).strip("/") for e in root_data.get("workspace", {}).get("exclude", [])]
    members = [str(m).strip("/") for m in root_data.get("workspace", {}).get("members", ["crates/*"])]

    found: set[Path] = {root_manifest}
    for pattern in members:
        for candidate in engine_root.glob(pattern):
            mpath = candidate / "Cargo.toml" if candidate.is_dir() else candidate
            if mpath.name != "Cargo.toml" or not mpath.is_file():
                continue
            rel_dir = _rel_posix(mpath.parent, engine_root)
            if any(rel_dir == ex or rel_dir.startswith(ex + "/") or fnmatch.fnmatch(rel_dir, ex) for ex in excludes):
                continue
            found.add(mpath.resolve())
    for direct in engine_root.glob("crates/*/Cargo.toml"):
        rel_dir = _rel_posix(direct.parent, engine_root)
        if any(rel_dir == ex or rel_dir.startswith(ex + "/") or fnmatch.fnmatch(rel_dir, ex) for ex in excludes):
            continue
        found.add(direct.resolve())
    return sorted(found)


def _canonicalize_tree_bevy_location(
    name: str,
    local_path: str,
    *,
    engine_root: Path,
    vendor_by_name: Mapping[str, Path],
) -> tuple[bool, str, str]:
    """Validate and canonicalize a `cargo tree` local path for a Bevy crate.

    Supports both local paths on the current host and cross-host captures (e.g. NAS paths).
    Returns (is_valid_vendor_path, canonical_location_key, reason_if_invalid).
    """
    vendor_root = (engine_root / "vendor" / "bevy").resolve()
    expected_manifest = vendor_by_name.get(name)
    expected_dir = expected_manifest.parent.resolve() if expected_manifest is not None else None
    expected_rel = expected_dir.relative_to(vendor_root).as_posix() if expected_dir is not None else None

    lp = Path(local_path)
    if lp.exists():
        resolved = lp.resolve()
        if expected_dir is not None and resolved == expected_dir:
            return True, f"vendor/bevy/{expected_rel}" if expected_rel != "." else "vendor/bevy", ""
        if resolved == vendor_root or resolved.is_relative_to(vendor_root):
            rel = resolved.relative_to(vendor_root).as_posix()
            if expected_rel is not None and rel != expected_rel:
                return False, str(resolved), f"points to vendor/bevy/{rel}, expected vendor/bevy/{expected_rel}"
            return True, f"vendor/bevy/{rel}" if rel != "." else "vendor/bevy", ""
        return False, str(resolved), f"path {resolved} is outside embedded {vendor_root}"

    # Cross-host path fallback (path from another machine, e.g. NAS).
    norm = local_path.replace("\\", "/").rstrip("/")
    marker = "/vendor/bevy"
    idx = norm.find(marker)
    if idx == -1 and not norm.startswith("vendor/bevy"):
        return False, norm, f"path {local_path!r} does not reference embedded vendor/bevy"
    sub = norm[idx + len(marker) :].lstrip("/") if idx != -1 else norm[len("vendor/bevy") :].lstrip("/")
    sub_norm = sub or "."
    if expected_rel is not None and sub_norm != expected_rel:
        return False, norm, f"cross-host path suffix 'vendor/bevy/{sub_norm}' does not match expected 'vendor/bevy/{expected_rel}'"
    canonical = f"vendor/bevy/{sub_norm}" if sub_norm != "." else "vendor/bevy"
    return True, canonical, ""


def check_single_embedded_bevy(
    engine_root: Path,
    *,
    tree_files: Sequence[tuple[str, Path]] = (),
    game_root: Path | None = None,
    allow_git_deps: Sequence[str] = (),
) -> dict[str, Any]:
    """Verify single embedded vendor/bevy across manifests, Cargo.lock, and optional cargo tree files."""
    root = engine_root.resolve()
    findings: list[Finding] = []
    allowed_git = set(allow_git_deps)

    vendor_by_name, vendor_manifests = _discover_vendor_bevy_packages(root, findings)
    vendor_root = (root / "vendor" / "bevy").resolve()
    vendor_ws_data = vendor_manifests.get((vendor_root / "Cargo.toml").resolve(), {})

    root_manifest = root / "Cargo.toml"
    root_data: dict[str, Any] = {}
    if not root_manifest.is_file():
        findings.append(Finding(
            rule="engine_manifest_missing",
            severity="error",
            path=str(root_manifest),
            line=None,
            message=f"Engine root Cargo.toml missing: {root_manifest}",
            detail={},
        ))
    else:
        try:
            root_data = tomllib.loads(root_manifest.read_text(encoding="utf-8"))
        except (OSError, tomllib.TOMLDecodeError) as exc:
            findings.append(Finding(
                rule="engine_manifest_parse_error",
                severity="error",
                path="Cargo.toml",
                line=None,
                message=f"Failed to parse root Cargo.toml: {exc}",
                detail={},
            ))

    engine_manifests = _discover_engine_manifests(root, root_data) if root_data else []
    manifests_checked = 0

    def audit_manifest(
        mpath: Path,
        data: dict[str, Any],
        *,
        ws_root: Path,
        ws_data: dict[str, Any],
        display_root: Path,
    ) -> None:
        nonlocal manifests_checked
        manifests_checked += 1
        rel = _rel_posix(mpath, display_root)
        for section, dep_key, raw_spec in _iter_dependency_tables(data):
            if section == "workspace.dependencies":
                spec = {"version": raw_spec} if isinstance(raw_spec, str) else (dict(raw_spec) if isinstance(raw_spec, dict) else {})
                base_dir = ws_root
                err = None
            else:
                spec, base_dir, err = _resolve_workspace_dep(
                    dep_key,
                    raw_spec,
                    manifest_dir=mpath.parent,
                    workspace_root=ws_root,
                    workspace_data=ws_data,
                )
            pkg_name = str(spec.get("package", dep_key))
            if err and is_bevy_crate(pkg_name):
                findings.append(Finding(
                    rule="bevy_workspace_dep_missing",
                    severity="error",
                    path=rel,
                    line=None,
                    message=err,
                    detail={"section": section, "dep_key": dep_key, "package": pkg_name},
                ))
                continue

            if "git" in spec:
                if is_bevy_crate(pkg_name):
                    findings.append(Finding(
                        rule="bevy_git_dependency",
                        severity="error",
                        path=rel,
                        line=None,
                        message=f"Bevy crate '{pkg_name}' uses forbidden git source in {rel} [{section}]",
                        detail={"package": pkg_name, "section": section, "git": spec.get("git")},
                    ))
                elif pkg_name not in allowed_git:
                    findings.append(Finding(
                        rule="unexpected_git_dependency",
                        severity="error",
                        path=rel,
                        line=None,
                        message=f"Unexpected git dependency '{pkg_name}' in {rel} [{section}]",
                        detail={"package": pkg_name, "section": section, "git": spec.get("git")},
                    ))
                continue

            if not is_bevy_crate(pkg_name):
                continue

            if "path" not in spec:
                findings.append(Finding(
                    rule="bevy_external_registry_dependency",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"Bevy crate '{pkg_name}' in {rel} [{section}] comes from crates.io/registry instead of vendor/bevy",
                    detail={"package": pkg_name, "section": section, "spec": spec},
                ))
                continue

            target_manifest = (base_dir / str(spec["path"]) / "Cargo.toml").resolve()
            if pkg_name not in vendor_by_name:
                findings.append(Finding(
                    rule="bevy_unknown_vendored_package",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"Bevy crate '{pkg_name}' in {rel} [{section}] is not in embedded vendor/bevy",
                    detail={"package": pkg_name, "path": str(spec["path"]), "resolved": str(target_manifest)},
                ))
            elif target_manifest != vendor_by_name[pkg_name]:
                findings.append(Finding(
                    rule="bevy_external_path_dependency",
                    severity="error",
                    path=rel,
                    line=None,
                    message=(
                        f"Bevy crate '{pkg_name}' in {rel} [{section}] points to {target_manifest}, "
                        f"expected embedded {vendor_by_name[pkg_name]}"
                    ),
                    detail={
                        "package": pkg_name,
                        "section": section,
                        "actual_manifest": str(target_manifest),
                        "expected_manifest": str(vendor_by_name[pkg_name]),
                    },
                ))

    # 1. Audit vendored Bevy manifests themselves.
    for vpath, vdata in sorted(vendor_manifests.items()):
        audit_manifest(vpath, vdata, ws_root=vendor_root, ws_data=vendor_ws_data, display_root=root)

    # 2. Audit engine root & workspace crate manifests.
    for epath in engine_manifests:
        raw = _read_text_if_not_binary(epath)
        if raw is None:
            continue
        try:
            edata = tomllib.loads(raw)
        except tomllib.TOMLDecodeError as exc:
            findings.append(Finding(
                rule="engine_manifest_parse_error",
                severity="error",
                path=_rel_posix(epath, root),
                line=None,
                message=f"Failed to parse {epath}: {exc}",
                detail={},
            ))
            continue
        audit_manifest(epath, edata, ws_root=root, ws_data=root_data, display_root=root)

    # 3. Optionally audit game workspace manifests if --game-root is provided.
    if game_root is not None and game_root.is_dir():
        groot = game_root.resolve()
        g_root_manifest = groot / "Cargo.toml"
        g_root_data: dict[str, Any] = {}
        if g_root_manifest.is_file():
            try:
                g_root_data = tomllib.loads(g_root_manifest.read_text(encoding="utf-8"))
            except (OSError, tomllib.TOMLDecodeError):
                g_root_data = {}
        for gpath in sorted({*( [g_root_manifest] if g_root_manifest.is_file() else [] ), *groot.glob("crates/*/Cargo.toml")}):
            raw = _read_text_if_not_binary(gpath)
            if raw is None:
                continue
            try:
                gdata = tomllib.loads(raw)
            except tomllib.TOMLDecodeError:
                continue
            audit_manifest(gpath, gdata, ws_root=groot, ws_data=g_root_data, display_root=groot)

    # 4. Audit Cargo.lock(s) for single-version local vendor/bevy resolution.
    lock_summary: dict[str, Any] = {}
    lock_targets: list[tuple[str, Path]] = []
    if (root / "Cargo.lock").is_file():
        lock_targets.append(("engine", root / "Cargo.lock"))
    else:
        findings.append(Finding(
            rule="engine_lockfile_missing",
            severity="error",
            path=str(root / "Cargo.lock"),
            line=None,
            message=f"Missing engine Cargo.lock: {root / 'Cargo.lock'}",
            detail={},
        ))
    if game_root is not None and (game_root / "Cargo.lock").is_file():
        lock_targets.append(("game", game_root / "Cargo.lock"))

    for role, lock_path in lock_targets:
        raw_lock = _read_text_if_not_binary(lock_path)
        if raw_lock is None:
            findings.append(Finding(
                rule="lockfile_unreadable",
                severity="error",
                path=str(lock_path),
                line=None,
                message=f"Unable to read {role} Cargo.lock",
                detail={"role": role},
            ))
            continue
        try:
            lock_data = tomllib.loads(raw_lock)
        except tomllib.TOMLDecodeError as exc:
            findings.append(Finding(
                rule="lockfile_parse_error",
                severity="error",
                path=str(lock_path),
                line=None,
                message=f"Invalid TOML in {role} Cargo.lock: {exc}",
                detail={"role": role},
            ))
            continue

        bevy_entries: dict[str, list[dict[str, Any]]] = {}
        for pkg in lock_data.get("package", []):
            name = str(pkg.get("name", ""))
            version = str(pkg.get("version", ""))
            source = pkg.get("source")
            if source and str(source).startswith("git+") and name not in allowed_git:
                rule = "bevy_lockfile_git_source" if is_bevy_crate(name) else "lockfile_git_dependency"
                findings.append(Finding(
                    rule=rule,
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Git dependency '{name}' ({source}) in {role} Cargo.lock",
                    detail={"role": role, "package": name, "version": version, "source": source},
                ))
            if role == "engine" and re.match(r"^ember[-_]", name, re.IGNORECASE):
                findings.append(Finding(
                    rule="game_dep_in_engine_lockfile",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Game crate '{name}' leaked into engine Cargo.lock",
                    detail={"role": role, "package": name},
                ))
            if not is_bevy_crate(name):
                continue
            bevy_entries.setdefault(name, []).append({"version": version, "source": source})
            if source is not None:
                findings.append(Finding(
                    rule="bevy_lockfile_external_source",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"External Bevy crate '{name}' v{version} ({source}) in {role} Cargo.lock",
                    detail={"role": role, "package": name, "version": version, "source": source},
                ))
            if name not in vendor_by_name:
                findings.append(Finding(
                    rule="bevy_lockfile_unknown_package",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Bevy crate '{name}' v{version} in {role} Cargo.lock does not exist in vendor/bevy",
                    detail={"role": role, "package": name, "version": version},
                ))

        for name, instances in sorted(bevy_entries.items()):
            if len(instances) > 1:
                findings.append(Finding(
                    rule="bevy_lockfile_duplicate_version",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Multiple copies/versions of Bevy crate '{name}' ({len(instances)}) in {role} Cargo.lock",
                    detail={"role": role, "package": name, "instances": instances},
                ))

        lock_summary[role] = {
            "path": str(lock_path),
            "bevy_crates_resolved": len(bevy_entries),
            "total_packages": len(lock_data.get("package", [])),
        }

    # 5. Audit optional cargo tree outputs for Bevy source provenance & single-version uniqueness.
    tree_summary: list[dict[str, Any]] = []
    global_bevy_versions: dict[str, set[tuple[str, str]]] = {}

    for label, tree_path in tree_files:
        raw_tree = _read_text_if_not_binary(tree_path)
        if raw_tree is None:
            findings.append(Finding(
                rule="cargo_tree_unreadable",
                severity="error",
                path=str(tree_path),
                line=None,
                message=f"Unable to read cargo tree file ({label}): {tree_path}",
                detail={"label": label},
            ))
            continue
        entries = parse_cargo_tree_text(raw_tree)
        if not entries:
            findings.append(Finding(
                rule="cargo_tree_empty",
                severity="error",
                path=str(tree_path),
                line=None,
                message=f"Cargo tree file ({label}) contains 0 parsed crate entries: {tree_path}",
                detail={"label": label},
            ))
            continue

        tree_bevy_instances: dict[str, set[tuple[str, str]]] = {}
        for e in entries:
            name = e["name"]
            if e["git_url"] and name not in allowed_git:
                rule = "bevy_tree_git_source" if is_bevy_crate(name) else "tree_git_dependency"
                findings.append(Finding(
                    rule=rule,
                    severity="error",
                    path=str(tree_path),
                    line=e["line"],
                    message=f"Git dependency '{name}' ({e['git_url']}) in cargo tree ({label}) line {e['line']}",
                    detail={"label": label, **e},
                ))
            if not is_bevy_crate(name):
                continue

            if e["git_url"]:
                loc_key = e["git_url"]
            elif not e["local_path"]:
                loc_key = "crates.io/registry"
                findings.append(Finding(
                    rule="bevy_tree_external_registry",
                    severity="error",
                    path=str(tree_path),
                    line=e["line"],
                    message=f"External registry Bevy crate '{name}' v{e['version']} in cargo tree ({label}) line {e['line']}",
                    detail={"label": label, **e},
                ))
            else:
                ok_loc, loc_key, reason = _canonicalize_tree_bevy_location(
                    name,
                    e["local_path"],
                    engine_root=root,
                    vendor_by_name=vendor_by_name,
                )
                if not ok_loc:
                    findings.append(Finding(
                        rule="bevy_tree_external_path",
                        severity="error",
                        path=str(tree_path),
                        line=e["line"],
                        message=f"Bevy crate '{name}' in cargo tree ({label}) line {e['line']} outside vendor/bevy: {reason}",
                        detail={"label": label, "reason": reason, **e},
                    ))
                if name not in vendor_by_name:
                    findings.append(Finding(
                        rule="bevy_tree_unknown_package",
                        severity="error",
                        path=str(tree_path),
                        line=e["line"],
                        message=f"Bevy crate '{name}' in cargo tree ({label}) line {e['line']} is not in vendor/bevy",
                        detail={"label": label, **e},
                    ))

            ident = (e["version"], loc_key)
            tree_bevy_instances.setdefault(name, set()).add(ident)
            global_bevy_versions.setdefault(name, set()).add(ident)

        for name, insts in sorted(tree_bevy_instances.items()):
            if len(insts) > 1:
                findings.append(Finding(
                    rule="bevy_tree_duplicate_version",
                    severity="error",
                    path=str(tree_path),
                    line=None,
                    message=f"Multiple Bevy versions/copies of '{name}' resolved in cargo tree ({label}): {sorted(insts)}",
                    detail={"label": label, "package": name, "instances": [{"version": v, "location": loc} for v, loc in sorted(insts)]},
                ))

        tree_summary.append({
            "label": label,
            "path": str(tree_path),
            "entries": len(entries),
            "bevy_crates": sorted(tree_bevy_instances.keys()),
        })

    # Also detect conflicting Bevy versions across multiple provided cargo tree files.
    if len(tree_summary) > 1:
        for name, insts in sorted(global_bevy_versions.items()):
            if len(insts) > 1:
                # Only emit cross-tree duplicate if not already flagged within a single tree.
                already = any(f.rule == "bevy_tree_duplicate_version" and f.detail.get("package") == name for f in findings)
                if not already:
                    findings.append(Finding(
                        rule="bevy_tree_duplicate_version",
                        severity="error",
                        path=str(root),
                        line=None,
                        message=f"Conflicting Bevy versions/copies of '{name}' across cargo trees: {sorted(insts)}",
                        detail={"package": name, "instances": [{"version": v, "location": loc} for v, loc in sorted(insts)]},
                    ))

    return {
        "ok": len(findings) == 0,
        "vendor_packages_count": len(vendor_by_name),
        "manifests_checked": manifests_checked,
        "lockfiles": lock_summary,
        "trees": tree_summary,
        "findings": [f.to_dict() for f in findings],
    }


def check_upstream_licenses(
    engine_root: Path,
    *,
    required_files: Sequence[str] = REQUIRED_LICENSE_FILES,
) -> dict[str, Any]:
    """Verify upstream Bevy licenses, attributions, mikktspace notice, and BEVY.md exist and are non-empty."""
    root = engine_root.resolve()
    findings: list[Finding] = []
    checked: list[dict[str, Any]] = []

    for rel in required_files:
        fpath = root / rel
        if not fpath.is_file():
            findings.append(Finding(
                rule="missing_upstream_license_file",
                severity="error",
                path=rel,
                line=None,
                message=f"Required upstream license/attribution file missing: {rel}",
                detail={"relative_path": rel},
            ))
            checked.append({"path": rel, "exists": False, "bytes": 0, "ok": False})
            continue
        raw = _read_text_if_not_binary(fpath)
        size = fpath.stat().st_size
        if raw is None or not raw.strip():
            findings.append(Finding(
                rule="empty_upstream_license_file",
                severity="error",
                path=rel,
                line=None,
                message=f"Required upstream license/attribution file is empty or unreadable: {rel}",
                detail={"relative_path": rel, "bytes": size},
            ))
            checked.append({"path": rel, "exists": True, "bytes": size, "ok": False})
            continue
        checked.append({"path": rel, "exists": True, "bytes": size, "ok": True})

    return {
        "ok": len(findings) == 0,
        "files": checked,
        "findings": [f.to_dict() for f in findings],
    }


def check_r8_crate_boundaries(
    search_roots: Sequence[Path],
) -> dict[str, Any]:
    """Verify finalized R8 pure-sim crates (simivo-scene, simivo-save, simivo-media) and Bevy adapter isolation.

    Enforces:
      - `simivo-scene` (`crates/scene`): `serde` + std ONLY; zero `simivo-core`, Bevy, GPU, window, audio.
      - `simivo-save` (`crates/save`): `serde`, `serde_json` + std ONLY; zero `simivo-core`, Bevy, external hash crates.
      - `simivo-media` (`crates/media`): `serde` + std ONLY; zero `simivo-core`, Bevy, `wgpu`, `rodio`, `cpal`, hardware crates.
      - Embedded Bevy adapters live ONLY inside `crates/bevy` (never inside generic engine crates outside `crates/bevy`).
    """
    findings: list[Finding] = []
    checked_r8_crates: dict[str, Any] = {}
    seen_manifests: set[Path] = set()

    for root in search_roots:
        eroot = root.resolve()
        if not eroot.is_dir():
            continue
        root_manifest = eroot / "Cargo.toml"
        root_data: dict[str, Any] = {}
        if root_manifest.is_file():
            try:
                root_data = tomllib.loads(root_manifest.read_text(encoding="utf-8"))
            except (OSError, tomllib.TOMLDecodeError):
                root_data = {}

        # 1. Check finalized R8 crate contracts when present.
        for crate_name, spec in R8_PURE_SIM_CRATES.items():
            mpath = eroot / spec["dir"] / "Cargo.toml"
            if not mpath.is_file():
                continue
            resolved = mpath.resolve()
            if resolved in seen_manifests:
                continue
            seen_manifests.add(resolved)
            raw = _read_text_if_not_binary(resolved) or ""
            try:
                mdata = tomllib.loads(raw)
            except tomllib.TOMLDecodeError as exc:
                findings.append(Finding(
                    rule="r8_crate_manifest_invalid",
                    severity="error",
                    path=_rel_posix(resolved, eroot),
                    line=None,
                    message=f"Failed to parse {crate_name} Cargo.toml: {exc}",
                    detail={"crate": crate_name},
                ))
                continue

            normal_deps: set[str] = set()
            non_dev_deps: set[str] = set()
            for section, dep_key, raw_dep in _iter_dependency_tables(mdata):
                if section == "workspace.dependencies" or section.endswith("dev-dependencies"):
                    continue
                dep_spec, _, _ = _resolve_workspace_dep(
                    dep_key,
                    raw_dep,
                    manifest_dir=resolved.parent,
                    workspace_root=eroot,
                    workspace_data=root_data,
                )
                dep_pkg = str(dep_spec.get("package", dep_key))
                non_dev_deps.add(dep_pkg)
                if not section.endswith("build-dependencies"):
                    normal_deps.add(dep_pkg)

            allowed = spec["allowed_normal_deps"]
            rel = _rel_posix(resolved, eroot)
            if "simivo-core" in non_dev_deps:
                findings.append(Finding(
                    rule="r8_crate_depends_on_simivo_core",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"R8 crate '{crate_name}' must have ZERO dependency on simivo-core",
                    detail={"crate": crate_name, "non_dev_deps": sorted(non_dev_deps)},
                ))
            bevy_leaks = sorted(d for d in non_dev_deps if is_bevy_crate(d) or d == "simivo-bevy")
            if bevy_leaks:
                findings.append(Finding(
                    rule="r8_crate_bevy_leak",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"R8 pure-sim crate '{crate_name}' must not depend on Bevy crates {bevy_leaks} (Bevy adapters belong ONLY in crates/bevy)",
                    detail={"crate": crate_name, "bevy_deps": bevy_leaks},
                ))
            hw_leaks = sorted(d for d in non_dev_deps if is_forbidden_pure_sim_crate(d))
            if hw_leaks:
                findings.append(Finding(
                    rule="r8_crate_hardware_dep_leak",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"R8 pure-sim crate '{crate_name}' must not depend on GPU/window/audio hardware crates {hw_leaks}",
                    detail={"crate": crate_name, "hardware_deps": hw_leaks},
                ))
            extra_normal = sorted(
                d for d in normal_deps
                if d not in allowed
                and d != "simivo-core"
                and not is_bevy_crate(d)
                and d != "simivo-bevy"
                and not is_forbidden_pure_sim_crate(d)
            )
            if extra_normal:
                findings.append(Finding(
                    rule="r8_crate_dependency_boundary_violation",
                    severity="error",
                    path=rel,
                    line=None,
                    message=(
                        f"R8 crate '{crate_name}' has unauthorized normal dependencies {extra_normal} "
                        f"(allowed: {sorted(allowed)} + std)"
                    ),
                    detail={"crate": crate_name, "unexpected_deps": extra_normal, "allowed_deps": sorted(allowed)},
                ))

            checked_r8_crates[f"{crate_name}@{resolved}"] = {
                "path": str(resolved),
                "normal_deps": sorted(normal_deps),
                "allowed_normal_deps": sorted(allowed),
            }

        # 2. Enforce that embedded Bevy adapters live ONLY inside `crates/bevy` (outside scene crates).
        crates_dir = eroot / "crates"
        if crates_dir.is_dir():
            for child in sorted(crates_dir.iterdir()):
                if not child.is_dir() or child.name in SKIP_DIRS or child.name in ALLOWED_BEVY_ADAPTER_CRATE_DIRS:
                    continue
                if child.name in DEFAULT_SCENE_CRATES:
                    continue
                mpath = child / "Cargo.toml"
                if not mpath.is_file():
                    continue
                raw = _read_text_if_not_binary(mpath) or ""
                try:
                    mdata = tomllib.loads(raw)
                except tomllib.TOMLDecodeError:
                    continue
                pkg_name = str(mdata.get("package", {}).get("name", child.name))
                for section, dep_key, raw_dep in _iter_dependency_tables(mdata):
                    if section == "workspace.dependencies" or section.endswith("dev-dependencies"):
                        continue
                    dep_spec, _, _ = _resolve_workspace_dep(
                        dep_key,
                        raw_dep,
                        manifest_dir=child,
                        workspace_root=eroot,
                        workspace_data=root_data,
                    )
                    dep_pkg = str(dep_spec.get("package", dep_key))
                    if is_bevy_crate(dep_pkg) or dep_pkg == "simivo-bevy":
                        findings.append(Finding(
                            rule="bevy_adapter_outside_bevy_crate",
                            severity="error",
                            path=_rel_posix(mpath, eroot),
                            line=None,
                            message=(
                                f"Generic engine crate '{pkg_name}' ({child.name}) depends on '{dep_pkg}' in [{section}]; "
                                "embedded Bevy adapters must live ONLY inside crates/bevy"
                            ),
                            detail={"crate": pkg_name, "section": section, "bevy_dep": dep_pkg},
                        ))

    return {
        "ok": len(findings) == 0,
        "r8_crates": checked_r8_crates,
        "findings": [f.to_dict() for f in findings],
    }


def _git_head(repo_dir: Path) -> str | None:
    try:
        out = subprocess.check_output(
            ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        return out or None
    except (OSError, subprocess.SubprocessError):
        return None


def _sha_matches(actual: str, expected: str) -> bool:
    a = actual.strip().lower()
    e = expected.strip().lower()
    if not a or not e:
        return False
    return a == e or (len(e) >= 7 and a.startswith(e))


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _verify_sha256_pin_file(
    pin_file: Path,
    base_dir: Path,
    label: str,
    findings: list[Finding],
    *,
    required_entries: Sequence[str] = (),
) -> dict[str, Any]:
    """Verify `<sha256>  <relative-path>` pin manifest (e.g. tools/engine.sha256, tools/r8-modules.sha256)."""
    info: dict[str, Any] = {
        "pin_file": str(pin_file),
        "base_dir": str(base_dir),
        "verified": 0,
        "total": 0,
        "entries": [],
        "ok": True,
    }
    raw = _read_text_if_not_binary(pin_file)
    if raw is None:
        info["ok"] = False
        findings.append(Finding(
            rule="provenance_pin_unreadable",
            severity="error",
            path=str(pin_file),
            line=None,
            message=f"Unable to read {label} pin file: {pin_file}",
            detail={"label": label},
        ))
        return info

    lines = [
        (idx, ln.strip())
        for idx, ln in enumerate(raw.splitlines(), 1)
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    if not lines:
        info["ok"] = False
        findings.append(Finding(
            rule="provenance_pin_empty",
            severity="error",
            path=str(pin_file),
            line=None,
            message=f"{label} pin file contains 0 entries: {pin_file}",
            detail={"label": label},
        ))
        return info

    info["total"] = len(lines)
    seen_rel_paths: set[str] = set()
    for lineno, line_text in lines:
        parts = line_text.split(None, 1)
        if len(parts) != 2 or not HEX64_RE.match(parts[0].lower()):
            info["ok"] = False
            findings.append(Finding(
                rule="provenance_pin_malformed",
                severity="error",
                path=str(pin_file),
                line=lineno,
                message=f"Malformed {label} pin line {lineno}: {line_text[:120]}",
                detail={"label": label},
            ))
            continue
        expected_sha = parts[0].lower()
        rel_target = parts[1].strip().lstrip("./")
        seen_rel_paths.add(rel_target)
        info["entries"].append(rel_target)
        target = base_dir / rel_target
        if not target.is_file():
            info["ok"] = False
            findings.append(Finding(
                rule="provenance_pin_missing_file",
                severity="error",
                path=str(target),
                line=lineno,
                message=f"{label} pinned file missing: {rel_target}",
                detail={"label": label, "pin_file": str(pin_file), "rel_path": rel_target},
            ))
            continue
        actual_sha = _sha256_file(target)
        if actual_sha != expected_sha:
            info["ok"] = False
            findings.append(Finding(
                rule="provenance_pin_hash_mismatch",
                severity="error",
                path=str(target),
                line=lineno,
                message=f"{label} hash mismatch for {rel_target}: expected {expected_sha}, got {actual_sha}",
                detail={
                    "label": label,
                    "rel_path": rel_target,
                    "expected_sha256": expected_sha,
                    "actual_sha256": actual_sha,
                },
            ))
        else:
            info["verified"] += 1

    for req in required_entries:
        norm_req = req.lstrip("./")
        if norm_req not in seen_rel_paths and f".engine-r8/{norm_req}" not in seen_rel_paths:
            info["ok"] = False
            findings.append(Finding(
                rule="r8_pin_missing_root_cargo_toml" if norm_req == "Cargo.toml" else "provenance_pin_missing_required_entry",
                severity="error",
                path=str(pin_file),
                line=None,
                message=f"{label} must include required entry '{norm_req}' (missing from {pin_file})",
                detail={"label": label, "required_entry": norm_req, "present_entries": sorted(seen_rel_paths)},
            ))
    return info


def check_r8_cross_repo_pin(
    game_root: Path,
    *,
    expected_r5_sha: str | None = None,
    expected_r8_sha: str | None = None,
    require_r8_pin: bool = False,
) -> dict[str, Any]:
    """Verify game repo dual-symlink pinning: `.engine` (R5) + `.engine-r8` (R8) and sha256 pin files."""
    groot = game_root.resolve()
    findings: list[Finding] = []
    info: dict[str, Any] = {
        "game_root": str(groot),
        "engine_symlink": None,
        "engine_r8_symlink": None,
        "pin_files": {},
    }

    # 1. `.engine` -> R5 940c095 + tools/engine.sha256
    link_r5 = groot / ".engine"
    if not link_r5.exists() and not link_r5.is_symlink():
        findings.append(Finding(
            rule="provenance_missing_engine_link",
            severity="error",
            path=str(link_r5),
            line=None,
            message=f"Missing .engine symlink/directory in game root: {link_r5}",
            detail={},
        ))
    elif link_r5.is_symlink() and not link_r5.exists():
        findings.append(Finding(
            rule="provenance_broken_engine_link",
            severity="error",
            path=str(link_r5),
            line=None,
            message=f"Broken .engine symlink -> {os.readlink(link_r5)}",
            detail={"raw_target": os.readlink(link_r5)},
        ))
    else:
        resolved_r5 = link_r5.resolve(strict=True)
        r5_head = _git_head(resolved_r5)
        info["engine_symlink"] = {
            "path": str(link_r5),
            "is_symlink": link_r5.is_symlink(),
            "raw_target": os.readlink(link_r5) if link_r5.is_symlink() else None,
            "resolved_target": str(resolved_r5),
            "git_head": r5_head,
        }
        if expected_r5_sha:
            if r5_head is None:
                findings.append(Finding(
                    rule="provenance_missing_link_git_head",
                    severity="error",
                    path=str(resolved_r5),
                    line=None,
                    message=f"Unable to read git HEAD for .engine target {resolved_r5}",
                    detail={"expected_sha": expected_r5_sha},
                ))
            elif not _sha_matches(r5_head, expected_r5_sha):
                findings.append(Finding(
                    rule="provenance_r5_sha_mismatch",
                    severity="error",
                    path=str(link_r5),
                    line=None,
                    message=f".engine target HEAD {r5_head} does not match expected R5 {expected_r5_sha}",
                    detail={"actual_sha": r5_head, "expected_sha": expected_r5_sha},
                ))
        r5_pin = groot / "tools" / "engine.sha256"
        if r5_pin.is_file():
            info["pin_files"]["engine.sha256"] = _verify_sha256_pin_file(
                r5_pin, resolved_r5, "tools/engine.sha256", findings
            )

    # 2. `.engine-r8` -> R8 modules checkout + tools/r8-modules.sha256 (must include Cargo.toml)
    link_r8 = groot / ".engine-r8"
    r8_pin = groot / "tools" / "r8-modules.sha256"
    check_r8 = require_r8_pin or link_r8.exists() or link_r8.is_symlink() or r8_pin.is_file() or expected_r8_sha is not None
    if check_r8:
        if not link_r8.exists() and not link_r8.is_symlink():
            findings.append(Finding(
                rule="provenance_missing_r8_link",
                severity="error",
                path=str(link_r8),
                line=None,
                message=f"Missing .engine-r8 symlink/directory in game root: {link_r8}",
                detail={},
            ))
        elif link_r8.is_symlink() and not link_r8.exists():
            findings.append(Finding(
                rule="provenance_broken_r8_link",
                severity="error",
                path=str(link_r8),
                line=None,
                message=f"Broken .engine-r8 symlink -> {os.readlink(link_r8)}",
                detail={"raw_target": os.readlink(link_r8)},
            ))
        else:
            resolved_r8 = link_r8.resolve(strict=True)
            r8_head = _git_head(resolved_r8)
            info["engine_r8_symlink"] = {
                "path": str(link_r8),
                "is_symlink": link_r8.is_symlink(),
                "raw_target": os.readlink(link_r8) if link_r8.is_symlink() else None,
                "resolved_target": str(resolved_r8),
                "git_head": r8_head,
            }
            if expected_r8_sha:
                if r8_head is None:
                    findings.append(Finding(
                        rule="provenance_missing_r8_git_head",
                        severity="error",
                        path=str(resolved_r8),
                        line=None,
                        message=f"Unable to read git HEAD for .engine-r8 target {resolved_r8}",
                        detail={"expected_sha": expected_r8_sha},
                    ))
                elif not _sha_matches(r8_head, expected_r8_sha):
                    findings.append(Finding(
                        rule="provenance_r8_sha_mismatch",
                        severity="error",
                        path=str(link_r8),
                        line=None,
                        message=f".engine-r8 target HEAD {r8_head} does not match expected R8 {expected_r8_sha}",
                        detail={"actual_sha": r8_head, "expected_sha": expected_r8_sha},
                    ))
            if r8_pin.is_file():
                info["pin_files"]["r8-modules.sha256"] = _verify_sha256_pin_file(
                    r8_pin,
                    resolved_r8,
                    "tools/r8-modules.sha256",
                    findings,
                    required_entries=("Cargo.toml",),
                )
            elif require_r8_pin:
                findings.append(Finding(
                    rule="provenance_missing_r8_pin",
                    severity="error",
                    path=str(r8_pin),
                    line=None,
                    message=f"Missing required R8 modules pin file: {r8_pin}",
                    detail={},
                ))

    return {
        "ok": len(findings) == 0,
        "info": info,
        "findings": [f.to_dict() for f in findings],
    }


def verify_single_core(
    *,
    tree_files: Sequence[tuple[str, Path]] = (),
    lockfile_path: Path | None = None,
    engine_root: Path | None = None,
    game_root: Path | None = None,
    expected_core_path: Path | None = None,
    require_core_present: bool = True,
) -> dict[str, Any]:
    """Full-edge single `simivo-core` audit across all cargo trees (normal/build/dev) and Cargo.lock.

    Asserts:
      1. Exactly ONE `simivo-core` resolves, and it comes strictly from `.engine/crates/core`
         (never from `.engine-r8/crates/core` or `.engine-r7/crates/core`).
      2. None of the zero-core R7/R8 crates (`simivo-scene`, `simivo-save`, `simivo-media`,
         `simivo-navigation`, `simivo-physics`, `simivo-ai`) depend on `simivo-core` on ANY edge.
    """
    findings: list[Finding] = []
    core_instances: dict[tuple[str, str], dict[str, Any]] = {}
    core_leaks: list[dict[str, Any]] = []

    expected_resolved_core: Path | None = None
    forbidden_r8_core: Path | None = None
    if expected_core_path is not None:
        expected_resolved_core = expected_core_path.resolve()
    elif game_root is not None and (game_root / ".engine" / "crates" / "core").exists():
        expected_resolved_core = (game_root / ".engine" / "crates" / "core").resolve()
    if game_root is not None and (game_root / ".engine-r8" / "crates" / "core").exists():
        forbidden_r8_core = (game_root / ".engine-r8" / "crates" / "core").resolve()

    # 1. Inspect ALL edges (normal, build, dev) of every provided cargo tree.
    for label, tree_path in tree_files:
        raw_tree = _read_text_if_not_binary(tree_path)
        if raw_tree is None:
            findings.append(Finding(
                rule="single_core_cargo_tree_unreadable",
                severity="error",
                path=str(tree_path),
                line=None,
                message=f"Unable to read cargo tree ({label}): {tree_path}",
                detail={"label": label},
            ))
            continue
        entries = parse_cargo_tree_text(raw_tree)
        for e in entries:
            if e["name"] != "simivo-core":
                continue
            loc_key = e["local_path"] or e["git_url"] or "registry"
            if e["local_path"]:
                lp = Path(e["local_path"])
                norm_loc = str(lp.resolve()) if lp.exists() else os.path.normpath(e["local_path"])
            else:
                norm_loc = loc_key
            ident = (e["version"], norm_loc)
            if ident not in core_instances:
                core_instances[ident] = {
                    "version": e["version"],
                    "raw_path": e["local_path"],
                    "resolved_path": norm_loc,
                    "git_url": e["git_url"],
                    "sources": [],
                }
            core_instances[ident]["sources"].append({"tree": str(tree_path), "line": e["line"], "section": e["section"]})

            leaking_ancestors = [a for a in e["ancestors"] if a in ZERO_CORE_ENGINE_CRATES]
            if leaking_ancestors:
                leak_info = {
                    "tree": str(tree_path),
                    "line": e["line"],
                    "section": e["section"],
                    "leaking_crates": leaking_ancestors,
                    "ancestors": e["ancestors"],
                    "raw": e["raw"],
                }
                core_leaks.append(leak_info)
                rule = (
                    "r8_crate_depends_on_simivo_core"
                    if any(a in R8_PURE_SIM_CRATES for a in leaking_ancestors)
                    else "engine_crate_depends_on_simivo_core"
                )
                findings.append(Finding(
                    rule=rule,
                    severity="error",
                    path=str(tree_path),
                    line=e["line"],
                    message=(
                        f"Zero-core crate(s) {leaking_ancestors} depend on simivo-core "
                        f"({e['section']} edge) in cargo tree line {e['line']}"
                    ),
                    detail=leak_info,
                ))

    if tree_files:
        if require_core_present and len(core_instances) == 0:
            findings.append(Finding(
                rule="single_core_missing",
                severity="error",
                path=str(tree_files[0][1]),
                line=None,
                message="Expected exactly one simivo-core in cargo tree, found 0",
                detail={},
            ))
        elif len(core_instances) > 1:
            findings.append(Finding(
                rule="multiple_simivo_core_resolved",
                severity="error",
                path=str(tree_files[0][1]),
                line=None,
                message=f"Multiple distinct simivo-core packages resolved ({len(core_instances)}); must be exactly 1",
                detail={"instances": list(core_instances.values())},
            ))

        for inst in core_instances.values():
            raw_p = inst["raw_path"] or ""
            norm_raw = raw_p.replace("\\", "/")
            res_p = Path(inst["resolved_path"]) if inst["raw_path"] else None

            wrong_source = False
            reason = ""
            if inst["git_url"] or not inst["raw_path"]:
                wrong_source = True
                reason = "simivo-core is not a local path from .engine/crates/core"
            elif ".engine-r8" in norm_raw or ".engine-r7" in norm_raw:
                wrong_source = True
                reason = f"simivo-core resolved from '{raw_p}' instead of .engine/crates/core"
            elif expected_resolved_core is not None and res_p is not None and res_p.exists():
                if res_p.resolve() != expected_resolved_core:
                    wrong_source = True
                    reason = f"resolved to {res_p.resolve()}, expected {expected_resolved_core}"
            elif (
                forbidden_r8_core is not None
                and res_p is not None
                and res_p.exists()
                and res_p.resolve() == forbidden_r8_core
                and forbidden_r8_core != expected_resolved_core
            ):
                wrong_source = True
                reason = f"resolved to forbidden .engine-r8 core at {forbidden_r8_core}"
            elif game_root is not None and not norm_raw.endswith(".engine/crates/core") and expected_resolved_core is None:
                wrong_source = True
                reason = f"path {raw_p!r} does not end with '.engine/crates/core'"

            if wrong_source:
                first_src = inst["sources"][0] if inst["sources"] else {}
                findings.append(Finding(
                    rule="simivo_core_wrong_source",
                    severity="error",
                    path=str(first_src.get("tree", "")),
                    line=first_src.get("line"),
                    message=f"simivo-core must resolve strictly from .engine/crates/core: {reason}",
                    detail={**inst, "expected_core_path": str(expected_resolved_core) if expected_resolved_core else None},
                ))

    # 2. Inspect Cargo.lock (game_root/Cargo.lock or explicit lockfile) for duplicate simivo-core and transitive leaks.
    eff_lock = lockfile_path
    if eff_lock is None and game_root is not None and (game_root / "Cargo.lock").is_file():
        eff_lock = game_root / "Cargo.lock"
    elif eff_lock is None and engine_root is not None and (engine_root / "Cargo.lock").is_file():
        eff_lock = engine_root / "Cargo.lock"

    lock_core_count: int | None = None
    if eff_lock is not None and eff_lock.is_file():
        raw_lock = _read_text_if_not_binary(eff_lock)
        if raw_lock is not None:
            try:
                lock_data = tomllib.loads(raw_lock)
                pkgs = lock_data.get("package", [])
                core_pkgs = [p for p in pkgs if p.get("name") == "simivo-core"]
                lock_core_count = len(core_pkgs)
                if lock_core_count > 1:
                    findings.append(Finding(
                        rule="multiple_simivo_core_resolved",
                        severity="error",
                        path=str(eff_lock),
                        line=None,
                        message=f"Cargo.lock contains {lock_core_count} simivo-core packages; must be exactly 1",
                        detail={"packages": core_pkgs},
                    ))
                elif require_core_present and not tree_files and lock_core_count == 0:
                    findings.append(Finding(
                        rule="single_core_missing",
                        severity="error",
                        path=str(eff_lock),
                        line=None,
                        message="Cargo.lock contains 0 simivo-core packages; expected 1",
                        detail={},
                    ))
                dep_graph: dict[str, set[str]] = {}
                for p in pkgs:
                    pname = str(p.get("name", ""))
                    deps = {str(d).split()[0] for d in p.get("dependencies", [])}
                    dep_graph.setdefault(pname, set()).update(deps)
                for zero_crate in sorted(ZERO_CORE_ENGINE_CRATES):
                    if zero_crate not in dep_graph:
                        continue
                    visited: set[str] = set()
                    queue = list(dep_graph[zero_crate])
                    while queue:
                        curr = queue.pop(0)
                        if curr == "simivo-core":
                            rule = (
                                "r8_crate_depends_on_simivo_core"
                                if zero_crate in R8_PURE_SIM_CRATES
                                else "engine_crate_depends_on_simivo_core"
                            )
                            findings.append(Finding(
                                rule=rule,
                                severity="error",
                                path=str(eff_lock),
                                line=None,
                                message=f"Cargo.lock shows zero-core crate '{zero_crate}' depends (directly or transitively) on simivo-core",
                                detail={"crate": zero_crate},
                            ))
                            break
                        if curr in visited:
                            continue
                        visited.add(curr)
                        queue.extend(dep_graph.get(curr, ()))
            except tomllib.TOMLDecodeError as exc:
                findings.append(Finding(
                    rule="single_core_lockfile_invalid",
                    severity="error",
                    path=str(eff_lock),
                    line=None,
                    message=f"Failed to parse Cargo.lock: {exc}",
                    detail={},
                ))

    return {
        "ok": len(findings) == 0,
        "core_instances": list(core_instances.values()),
        "lock_core_count": lock_core_count,
        "core_leaks": core_leaks,
        "findings": [f.to_dict() for f in findings],
    }


def check_pure_sim_isolation(
    engine_root: Path,
    *,
    tree_no_default: Sequence[Path] = (),
    tree_native: Sequence[Path] = (),
    pure_sim_crates: Sequence[str] = ("simivo",),
) -> dict[str, Any]:
    """Verify pure-simulation builds never hard-bind Bevy, window, GPU, or audio hardware crates."""
    root = engine_root.resolve()
    findings: list[Finding] = []

    # 1. Static manifest closure for `--no-default-features` of `simivo` and requested pure-sim crates.
    root_manifest = root / "Cargo.toml"
    static_closures: dict[str, list[str]] = {}
    if root_manifest.is_file():
        try:
            root_data = tomllib.loads(root_manifest.read_text(encoding="utf-8"))
        except (OSError, tomllib.TOMLDecodeError):
            root_data = {}
        manifests = _discover_engine_manifests(root, root_data) if root_data else []
        pkg_manifests: dict[str, tuple[Path, dict[str, Any]]] = {}
        for mpath in manifests:
            raw = _read_text_if_not_binary(mpath)
            if raw is None:
                continue
            try:
                mdata = tomllib.loads(raw)
            except tomllib.TOMLDecodeError:
                continue
            pname = mdata.get("package", {}).get("name")
            if pname:
                pkg_manifests[pname] = (mpath, mdata)

        for start_crate in pure_sim_crates:
            if start_crate not in pkg_manifests:
                continue
            visited: set[str] = set()
            queue: list[tuple[str, list[str]]] = [(start_crate, [start_crate])]
            reached: set[str] = set()
            while queue:
                curr, chain = queue.pop(0)
                if curr in visited:
                    continue
                visited.add(curr)
                if curr not in pkg_manifests:
                    continue
                mpath, mdata = pkg_manifests[curr]
                for section, dep_key, raw_spec in _iter_non_optional_normal_deps(mdata):
                    spec, _, _ = _resolve_workspace_dep(
                        dep_key,
                        raw_spec,
                        manifest_dir=mpath.parent,
                        workspace_root=root,
                        workspace_data=root_data,
                    )
                    dep_pkg = str(spec.get("package", dep_key))
                    reached.add(dep_pkg)
                    if is_forbidden_pure_sim_crate(dep_pkg):
                        findings.append(Finding(
                            rule="pure_sim_static_hardware_dep",
                            severity="error",
                            path=_rel_posix(mpath, root),
                            line=None,
                            message=(
                                f"Pure-sim crate '{start_crate}' (--no-default-features) unconditionally reaches "
                                f"forbidden hardware/window/GPU/audio crate '{dep_pkg}' via {' -> '.join([*chain, dep_pkg])}"
                            ),
                            detail={
                                "start_crate": start_crate,
                                "forbidden_crate": dep_pkg,
                                "section": section,
                                "chain": [*chain, dep_pkg],
                            },
                        ))
                    elif is_bevy_crate(dep_pkg) or dep_pkg == "simivo-bevy":
                        findings.append(Finding(
                            rule="pure_sim_static_bevy_dep",
                            severity="error",
                            path=_rel_posix(mpath, root),
                            line=None,
                            message=(
                                f"Pure-sim crate '{start_crate}' (--no-default-features) unconditionally reaches "
                                f"Bevy crate '{dep_pkg}' via {' -> '.join([*chain, dep_pkg])} (Bevy must be gated behind --features bevy)"
                            ),
                            detail={
                                "start_crate": start_crate,
                                "bevy_crate": dep_pkg,
                                "section": section,
                                "chain": [*chain, dep_pkg],
                            },
                        ))
                    if dep_pkg in pkg_manifests and dep_pkg not in visited:
                        queue.append((dep_pkg, [*chain, dep_pkg]))
            static_closures[start_crate] = sorted(reached)

    # 2. Check `--tree-no-default` resolved dependency trees (must be 100% free of hardware AND Bevy crates).
    no_default_reports: list[dict[str, Any]] = []
    for tpath in tree_no_default:
        raw = _read_text_if_not_binary(tpath)
        if raw is None:
            findings.append(Finding(
                rule="pure_sim_tree_unreadable",
                severity="error",
                path=str(tpath),
                line=None,
                message=f"Unable to read --tree-no-default file: {tpath}",
                detail={},
            ))
            continue
        entries = parse_cargo_tree_text(raw)
        if not entries:
            findings.append(Finding(
                rule="pure_sim_tree_empty",
                severity="error",
                path=str(tpath),
                line=None,
                message=f"--tree-no-default file has 0 parsed entries: {tpath}",
                detail={},
            ))
            continue
        leaked_hw: list[dict[str, Any]] = []
        leaked_bevy: list[dict[str, Any]] = []
        for e in entries:
            if e["section"] == "dev":
                continue
            if is_forbidden_pure_sim_crate(e["name"]):
                leak = {
                    "crate": e["name"],
                    "version": e["version"],
                    "line": e["line"],
                    "ancestors": e["ancestors"],
                    "raw": e["raw"],
                }
                leaked_hw.append(leak)
                findings.append(Finding(
                    rule="pure_sim_hardware_crate_leak",
                    severity="error",
                    path=str(tpath),
                    line=e["line"],
                    message=(
                        f"Pure-sim (--no-default-features) tree leaks forbidden hardware crate "
                        f"'{e['name']}' v{e['version']} at line {e['line']}"
                    ),
                    detail=leak,
                ))
            elif is_bevy_crate(e["name"]) or e["name"] == "simivo-bevy":
                leak = {
                    "crate": e["name"],
                    "version": e["version"],
                    "line": e["line"],
                    "ancestors": e["ancestors"],
                    "raw": e["raw"],
                }
                leaked_bevy.append(leak)
                findings.append(Finding(
                    rule="pure_sim_bevy_crate_leak",
                    severity="error",
                    path=str(tpath),
                    line=e["line"],
                    message=(
                        f"Pure-sim (--no-default-features) tree leaks Bevy crate "
                        f"'{e['name']}' v{e['version']} at line {e['line']} (must be enabled ONLY under --features bevy)"
                    ),
                    detail=leak,
                ))
        no_default_reports.append({
            "path": str(tpath),
            "entries": len(entries),
            "leaked_crates": sorted({x["crate"] for x in leaked_hw}),
            "leaked_bevy": sorted({x["crate"] for x in leaked_bevy}),
        })

    # 3. Check `--tree-native` resolved dependency trees (must have ZERO hardware crates AND ZERO Bevy crates).
    native_reports: list[dict[str, Any]] = []
    for tpath in tree_native:
        raw = _read_text_if_not_binary(tpath)
        if raw is None:
            findings.append(Finding(
                rule="native_tree_unreadable",
                severity="error",
                path=str(tpath),
                line=None,
                message=f"Unable to read --tree-native file: {tpath}",
                detail={},
            ))
            continue
        entries = parse_cargo_tree_text(raw)
        if not entries:
            findings.append(Finding(
                rule="native_tree_empty",
                severity="error",
                path=str(tpath),
                line=None,
                message=f"--tree-native file has 0 parsed entries: {tpath}",
                detail={},
            ))
            continue
        leaked_hw_nat: list[str] = []
        leaked_bevy_nat: list[str] = []
        for e in entries:
            if e["section"] == "dev":
                continue
            if is_forbidden_pure_sim_crate(e["name"]):
                leaked_hw_nat.append(e["name"])
                findings.append(Finding(
                    rule="pure_sim_hardware_crate_leak",
                    severity="error",
                    path=str(tpath),
                    line=e["line"],
                    message=f"Native tree leaks forbidden hardware crate '{e['name']}' at line {e['line']}",
                    detail=e,
                ))
            if is_bevy_crate(e["name"]) or e["name"] == "simivo-bevy":
                leaked_bevy_nat.append(e["name"])
                findings.append(Finding(
                    rule="native_tree_bevy_leak",
                    severity="error",
                    path=str(tpath),
                    line=e["line"],
                    message=f"Native tree leaks Bevy crate '{e['name']}' at line {e['line']}",
                    detail=e,
                ))
        native_reports.append({
            "path": str(tpath),
            "entries": len(entries),
            "leaked_hardware": sorted(set(leaked_hw_nat)),
            "leaked_bevy": sorted(set(leaked_bevy_nat)),
        })

    return {
        "ok": len(findings) == 0,
        "static_no_default_closures": static_closures,
        "tree_no_default": no_default_reports,
        "tree_native": native_reports,
        "findings": [f.to_dict() for f in findings],
    }


def _split_ident_tokens(ident: str) -> list[str]:
    tokens: list[str] = []
    for part in ident.split("_"):
        if not part:
            continue
        sub = TOKEN_SPLIT_RE.findall(part)
        if sub:
            tokens.extend(t.lower() for t in sub)
        else:
            tokens.append(part.lower())
    return tokens


def strip_rust_comments(source: str, *, strip_strings: bool = False) -> tuple[str, list[tuple[int, str]]]:
    """Strip Rust line/block comments (preserving newlines) and optionally extract string literals."""
    out: list[str] = []
    strings: list[tuple[int, str]] = []
    n = len(source)
    i = 0
    line = 1

    while i < n:
        ch = source[i]
        nxt = source[i + 1] if i + 1 < n else ""

        if ch == "/" and nxt == "/":
            i += 2
            while i < n and source[i] != "\n":
                i += 1
            continue

        if ch == "/" and nxt == "*":
            depth = 1
            i += 2
            while i < n and depth > 0:
                if source[i] == "/" and i + 1 < n and source[i + 1] == "*":
                    depth += 1
                    i += 2
                elif source[i] == "*" and i + 1 < n and source[i + 1] == "/":
                    depth -= 1
                    i += 2
                else:
                    if source[i] == "\n":
                        out.append("\n")
                        line += 1
                    i += 1
            out.append(" ")
            continue

        raw_prefix = 0
        if ch == "r":
            raw_prefix = 1
        elif ch in ("b", "c") and nxt == "r":
            raw_prefix = 2
        if raw_prefix:
            j = i + raw_prefix
            hashes = 0
            while j < n and source[j] == "#":
                hashes += 1
                j += 1
            if j < n and source[j] == '"':
                start_line = line
                j += 1
                buf: list[str] = []
                close = '"' + ("#" * hashes)
                while j < n:
                    if source.startswith(close, j):
                        j += len(close)
                        break
                    c = source[j]
                    buf.append(c)
                    if c == "\n":
                        line += 1
                    j += 1
                text = "".join(buf)
                strings.append((start_line, text))
                if strip_strings:
                    out.append(" " + ("\n" * text.count("\n")))
                else:
                    out.append(source[i:j])
                i = j
                continue

        if ch == '"':
            str_prefix = 0
        elif ch in ("b", "c") and nxt == '"':
            str_prefix = 1
        else:
            str_prefix = -1
        if str_prefix >= 0:
            start_line = line
            j = i + str_prefix + 1
            buf = []
            while j < n:
                c = source[j]
                if c == "\\" and j + 1 < n:
                    buf.append(c)
                    buf.append(source[j + 1])
                    if source[j + 1] == "\n":
                        line += 1
                    j += 2
                    continue
                if c == '"':
                    j += 1
                    break
                buf.append(c)
                if c == "\n":
                    line += 1
                j += 1
            text = "".join(buf)
            strings.append((start_line, text))
            if strip_strings:
                out.append(" " + ("\n" * text.count("\n")))
            else:
                out.append(source[i:j])
            i = j
            continue

        if ch == "'":
            char_prefix = 0
        elif ch == "b" and nxt == "'":
            char_prefix = 1
        else:
            char_prefix = -1
        if char_prefix >= 0:
            j = i + char_prefix + 1
            if j < n and source[j] == "\\":
                k = j + 2
                while k < n and source[k] not in ("'", "\n"):
                    k += 1
                if k < n and source[k] == "'":
                    out.append(" " if strip_strings else source[i : k + 1])
                    i = k + 1
                    continue
            elif j + 1 < n and source[j] != "\n" and source[j + 1] == "'":
                out.append(" " if strip_strings else source[i : j + 2])
                i = j + 2
                continue

        if ch == "\n":
            line += 1
        out.append(ch)
        i += 1

    return "".join(out), strings


def strip_cfg_test_blocks(code_no_comments: str) -> str:
    """Blank out `#[cfg(test)]` items (modules/functions) while preserving line numbers."""
    result = list(code_no_comments)
    pattern = re.compile(r"#\s*\[\s*cfg\s*\(\s*(?:test|all\s*\([^)]*\btest\b[^)]*\))\s*\)\s*\]")
    n = len(code_no_comments)
    pos = 0
    while True:
        m = pattern.search(code_no_comments, pos)
        if not m:
            break
        start = m.start()
        j = m.end()
        while j < n:
            while j < n and code_no_comments[j].isspace():
                j += 1
            if j < n and code_no_comments[j] == "#":
                bracket = code_no_comments.find("]", j)
                if bracket == -1:
                    break
                j = bracket + 1
            else:
                break
        brace_idx = -1
        semi_idx = -1
        k = j
        while k < n:
            if code_no_comments[k] == "{":
                brace_idx = k
                break
            if code_no_comments[k] == ";":
                semi_idx = k
                break
            k += 1
        if semi_idx != -1:
            end = semi_idx + 1
        elif brace_idx != -1:
            depth = 0
            k = brace_idx
            while k < n:
                if code_no_comments[k] == "{":
                    depth += 1
                elif code_no_comments[k] == "}":
                    depth -= 1
                    if depth == 0:
                        k += 1
                        break
                k += 1
            end = k
        else:
            end = m.end()
        for idx in range(start, end):
            if result[idx] != "\n":
                result[idx] = " "
        pos = end
    return "".join(result)


def _extract_use_tree_symbols(tree: str) -> tuple[list[str], bool, bool]:
    """Parse the body of a `use <crate>...;` item after `<crate>`.

    Returns (bound_symbols, has_wildcard, is_underscore_only).
    """
    text = tree.strip().rstrip(";").strip()
    if not text:
        return [], False, False
    if text == "as _":
        return [], False, True
    m_alias = re.fullmatch(r"as\s+([A-Za-z_][A-Za-z0-9_]*)", text)
    if m_alias:
        name = m_alias.group(1)
        return ([] if name == "_" else [name]), False, (name == "_")

    symbols: list[str] = []
    has_wildcard = False
    only_underscore = True

    def parse_group(segment: str, parent_leaf: str | None) -> None:
        nonlocal has_wildcard, only_underscore
        items: list[str] = []
        depth = 0
        start = 0
        for idx, ch in enumerate(segment):
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
            elif ch == "," and depth == 0:
                items.append(segment[start:idx].strip())
                start = idx + 1
        tail = segment[start:].strip()
        if tail:
            items.append(tail)

        for item in items:
            if not item:
                continue
            if "{" in item and item.endswith("}"):
                brace = item.index("{")
                prefix = item[:brace].strip().rstrip(":")
                inner = item[brace + 1 : -1]
                leaf = prefix.split("::")[-1].strip() if prefix else parent_leaf
                parse_group(inner, leaf)
                continue
            if item.endswith("::*") or item == "*":
                has_wildcard = True
                only_underscore = False
                continue
            as_match = re.search(r"\bas\s+([A-Za-z_][A-Za-z0-9_]*)\s*$", item)
            if as_match:
                alias = as_match.group(1)
                if alias != "_":
                    symbols.append(alias)
                    only_underscore = False
                continue
            leaf = item.split("::")[-1].strip()
            if leaf == "self":
                if parent_leaf:
                    symbols.append(parent_leaf)
                    only_underscore = False
            elif re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", leaf):
                symbols.append(leaf)
                only_underscore = False

    cleaned = text[2:].strip() if text.startswith("::") else text
    if cleaned.startswith("{") and cleaned.endswith("}"):
        parse_group(cleaned[1:-1], None)
    else:
        parse_group(cleaned, None)

    return sorted(set(symbols)), has_wildcard, (only_underscore and not symbols and not has_wildcard)


def _inspect_consumer_manifest(consumer_dir: Path, target_crate: str) -> dict[str, Any]:
    manifest_path = consumer_dir / "Cargo.toml"
    result: dict[str, Any] = {
        "manifest_path": str(manifest_path),
        "package_name": None,
        "normal_dep": False,
        "dev_only": False,
        "import_idents": [],
        "error": None,
    }
    if not manifest_path.is_file():
        result["error"] = "missing Cargo.toml"
        return result
    try:
        data = tomllib.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, tomllib.TOMLDecodeError) as exc:
        result["error"] = f"invalid Cargo.toml: {exc}"
        return result

    result["package_name"] = data.get("package", {}).get("name")
    normal_idents: set[str] = set()
    dev_idents: set[str] = set()

    for section, dep_key, spec in _iter_dependency_tables(data):
        if section == "workspace.dependencies":
            continue
        actual_pkg = spec.get("package", dep_key) if isinstance(spec, dict) else dep_key
        if actual_pkg != target_crate:
            continue
        rust_ident = dep_key.replace("-", "_")
        if section.endswith("dev-dependencies"):
            dev_idents.add(rust_ident)
        else:
            normal_idents.add(rust_ident)

    result["normal_dep"] = bool(normal_idents)
    result["dev_only"] = (not normal_idents) and bool(dev_idents)
    result["import_idents"] = sorted(normal_idents) if normal_idents else [target_crate.replace("-", "_")]
    return result


def _inspect_consumer_source(consumer_dir: Path, import_idents: Sequence[str]) -> dict[str, Any]:
    src_dir = consumer_dir / "src"
    imports_found: list[dict[str, Any]] = []
    usage_sites: list[dict[str, Any]] = []
    comment_or_test_mentions: list[dict[str, Any]] = []

    if not src_dir.is_dir():
        return {
            "src_exists": False,
            "imports_found": [],
            "usage_sites": [],
            "comment_or_test_mentions": [],
            "real_usage": False,
            "stub_only": False,
        }

    idents_alt = "|".join(re.escape(ident) for ident in import_idents)
    use_stmt_re = re.compile(
        rf"(?P<pub>pub(?:\s*\([^)]*\))?\s+)?use\s+(?:::)?(?P<crate>{idents_alt})(?P<rest>(?:\s*::[^;]+|\s+as\s+[A-Za-z_][A-Za-z0-9_]*)?)\s*;",
        re.DOTALL,
    )
    extern_stmt_re = re.compile(
        rf"(?P<pub>pub(?:\s*\([^)]*\))?\s+)?extern\s+crate\s+(?P<crate>{idents_alt})(?:\s+as\s+(?P<alias>[A-Za-z_][A-Za-z0-9_]*))?\s*;"
    )
    direct_path_re = re.compile(rf"\b(?:{idents_alt})::([A-Za-z_][A-Za-z0-9_]*)")
    any_mention_re = re.compile(rf"\b(?:{idents_alt})\b")
    wildcard_exec_re = re.compile(r"\b[A-Za-z_][A-Za-z0-9_]*\s*(?:::[A-Za-z_][A-Za-z0-9_]*|\()")

    for rs_file in sorted(src_dir.rglob("*.rs")):
        raw = _read_text_if_not_binary(rs_file)
        if raw is None:
            continue
        rel = _rel_posix(rs_file, consumer_dir)
        no_comments, _ = strip_rust_comments(raw, strip_strings=True)
        prod_code = strip_cfg_test_blocks(no_comments)

        file_bound_symbols: set[str] = set()
        file_has_wildcard = False
        file_has_non_reexport_import = False
        use_spans: list[tuple[int, int]] = []

        for m in use_stmt_re.finditer(prod_code):
            lineno = prod_code[: m.start()].count("\n") + 1
            is_pub = bool(m.group("pub"))
            rest = m.group("rest") or ""
            syms, wildcard, underscore_only = _extract_use_tree_symbols(rest)
            use_spans.append((m.start(), m.end()))
            imports_found.append({
                "file": rel,
                "line": lineno,
                "crate": m.group("crate"),
                "symbols": syms,
                "wildcard": wildcard,
                "underscore_only": underscore_only,
                "is_pub_reexport": is_pub,
            })
            if not underscore_only:
                if not is_pub:
                    file_bound_symbols.update(syms)
                    file_has_non_reexport_import = True
                    if wildcard:
                        file_has_wildcard = True

        for m in extern_stmt_re.finditer(prod_code):
            lineno = prod_code[: m.start()].count("\n") + 1
            alias = m.group("alias")
            is_pub = bool(m.group("pub"))
            use_spans.append((m.start(), m.end()))
            imports_found.append({
                "file": rel,
                "line": lineno,
                "crate": m.group("crate"),
                "symbols": [] if alias in (None, "_") else [alias],
                "wildcard": False,
                "underscore_only": alias == "_",
                "is_pub_reexport": is_pub,
            })
            if alias not in (None, "_") and not is_pub:
                file_bound_symbols.add(alias)

        body_chars = list(prod_code)
        for s, e in use_spans:
            for idx in range(s, e):
                if body_chars[idx] != "\n":
                    body_chars[idx] = " "
        body_code = "".join(body_chars)

        for m in direct_path_re.finditer(body_code):
            lineno = body_code[: m.start()].count("\n") + 1
            usage_sites.append({
                "file": rel,
                "line": lineno,
                "kind": "direct_path",
                "symbol": m.group(0),
            })

        if file_bound_symbols:
            sym_re = re.compile(r"\b(" + "|".join(re.escape(s) for s in sorted(file_bound_symbols)) + r")\b")
            for m in sym_re.finditer(body_code):
                lineno = body_code[: m.start()].count("\n") + 1
                usage_sites.append({
                    "file": rel,
                    "line": lineno,
                    "kind": "imported_symbol",
                    "symbol": m.group(1),
                })

        if file_has_wildcard and file_has_non_reexport_import:
            fn_bodies = re.findall(r"\bfn\s+[A-Za-z_][A-Za-z0-9_]*[^{;]*\{([^}]*)\}", body_code, re.DOTALL)
            for fn_body in fn_bodies:
                m_call = wildcard_exec_re.search(fn_body)
                if m_call:
                    usage_sites.append({
                        "file": rel,
                        "line": None,
                        "kind": "wildcard_body_usage",
                        "symbol": m_call.group(0).strip(),
                    })
                    break

        if not imports_found and not usage_sites and any_mention_re.search(raw):
            for lineno, line_text in enumerate(raw.splitlines(), 1):
                if any_mention_re.search(line_text):
                    comment_or_test_mentions.append({
                        "file": rel,
                        "line": lineno,
                        "snippet": line_text.strip()[:160],
                    })

    real_usage = len(usage_sites) > 0
    stub_only = (not real_usage) and (len(imports_found) > 0 or len(comment_or_test_mentions) > 0)
    return {
        "src_exists": True,
        "imports_found": imports_found,
        "usage_sites": usage_sites,
        "comment_or_test_mentions": comment_or_test_mentions,
        "real_usage": real_usage,
        "stub_only": stub_only,
    }


def check_dual_consumer(
    target_crate: str,
    consumer_paths: Sequence[Path],
) -> dict[str, Any]:
    """Verify at least two distinct gameplay consumers depend on and genuinely invoke target_crate."""
    findings: list[Finding] = []
    consumer_reports: list[dict[str, Any]] = []

    if len(consumer_paths) < 2:
        findings.append(Finding(
            rule="dual_consumer_insufficient_count",
            severity="error",
            path=target_crate,
            line=None,
            message=f"Dual-consumer check for '{target_crate}' requires at least 2 distinct consumers, got {len(consumer_paths)}",
            detail={"target_crate": target_crate, "count": len(consumer_paths)},
        ))

    resolved_seen: dict[Path, str] = {}
    pkg_names_seen: dict[str, Path] = {}

    for raw_path in consumer_paths:
        cpath = Path(raw_path)
        if not cpath.is_dir():
            findings.append(Finding(
                rule="dual_consumer_missing_path",
                severity="error",
                path=str(raw_path),
                line=None,
                message=f"Consumer path does not exist: {raw_path}",
                detail={"target_crate": target_crate},
            ))
            consumer_reports.append({"path": str(raw_path), "passed": False, "reason": "missing_path"})
            continue

        resolved = cpath.resolve()
        if resolved in resolved_seen:
            findings.append(Finding(
                rule="dual_consumer_not_distinct",
                severity="error",
                path=str(resolved),
                line=None,
                message=f"Dual-consumer paths resolve to identical crate directory: {resolved}",
                detail={"target_crate": target_crate, "duplicate_of": resolved_seen[resolved]},
            ))
        else:
            resolved_seen[resolved] = str(raw_path)

        manifest_info = _inspect_consumer_manifest(resolved, target_crate)
        pkg_name = manifest_info.get("package_name")
        if pkg_name:
            if pkg_name in pkg_names_seen and pkg_names_seen[pkg_name] != resolved:
                findings.append(Finding(
                    rule="dual_consumer_duplicate_package",
                    severity="error",
                    path=str(resolved),
                    line=None,
                    message=f"Two consumers share identical package name '{pkg_name}'",
                    detail={"target_crate": target_crate, "package_name": pkg_name},
                ))
            else:
                pkg_names_seen[pkg_name] = resolved

        consumer_ok = True
        if manifest_info["error"]:
            consumer_ok = False
            findings.append(Finding(
                rule="dual_consumer_missing_manifest",
                severity="error",
                path=str(resolved / "Cargo.toml"),
                line=None,
                message=f"Consumer '{resolved.name}' manifest error: {manifest_info['error']}",
                detail={"target_crate": target_crate},
            ))
        elif manifest_info["dev_only"]:
            consumer_ok = False
            findings.append(Finding(
                rule="dual_consumer_dev_only",
                severity="error",
                path=str(resolved / "Cargo.toml"),
                line=None,
                message=f"Consumer '{pkg_name or resolved.name}' lists '{target_crate}' only in [dev-dependencies]",
                detail={"target_crate": target_crate},
            ))
        elif not manifest_info["normal_dep"]:
            consumer_ok = False
            findings.append(Finding(
                rule="dual_consumer_missing_dependency",
                severity="error",
                path=str(resolved / "Cargo.toml"),
                line=None,
                message=f"Consumer '{pkg_name or resolved.name}' does not depend on '{target_crate}' in [dependencies]",
                detail={"target_crate": target_crate},
            ))

        src_info = _inspect_consumer_source(resolved, manifest_info["import_idents"])
        if not src_info["src_exists"]:
            consumer_ok = False
            findings.append(Finding(
                rule="dual_consumer_missing_src",
                severity="error",
                path=str(resolved / "src"),
                line=None,
                message=f"Consumer '{pkg_name or resolved.name}' has no src/ directory",
                detail={"target_crate": target_crate},
            ))
        elif not src_info["real_usage"]:
            consumer_ok = False
            if src_info["stub_only"]:
                findings.append(Finding(
                    rule="dual_consumer_stub_or_comment_only",
                    severity="error",
                    path=str(resolved / "src"),
                    line=None,
                    message=(
                        f"Consumer '{pkg_name or resolved.name}' references '{target_crate}' only in "
                        "comments, #[cfg(test)], `use ... as _`, pure re-export, or unused imports"
                    ),
                    detail={
                        "target_crate": target_crate,
                        "imports_found": src_info["imports_found"],
                        "comment_or_test_mentions": src_info["comment_or_test_mentions"],
                    },
                ))
            else:
                findings.append(Finding(
                    rule="dual_consumer_missing_usage",
                    severity="error",
                    path=str(resolved / "src"),
                    line=None,
                    message=f"Consumer '{pkg_name or resolved.name}' has no production API invocation of '{target_crate}'",
                    detail={"target_crate": target_crate, "import_idents": manifest_info["import_idents"]},
                ))

        consumer_reports.append({
            "path": str(resolved),
            "package_name": pkg_name,
            "manifest": manifest_info,
            "source": src_info,
            "passed": consumer_ok,
        })

    return {
        "ok": len(findings) == 0,
        "target_crate": target_crate,
        "consumers": consumer_reports,
        "findings": [f.to_dict() for f in findings],
    }


def _match_rw(text: str) -> list[tuple[str, str]]:
    hits: list[tuple[str, str]] = []
    for name, regex in RW_PATTERNS:
        m = regex.search(text)
        if m:
            hits.append((name, m.group(0)))
    return hits


def check_rw_independence(
    engine_root: Path,
    *,
    allowlist: Sequence[str] = DEFAULT_RW_ALLOWLIST,
    tree_files: Sequence[tuple[str, Path]] = (),
) -> dict[str, Any]:
    """Verify zero Rusted Warfare references, dependencies, or assets in engine_root and cargo trees."""
    root = engine_root.resolve()
    findings: list[Finding] = []
    allowlisted_mentions: list[dict[str, Any]] = []
    files_scanned = 0

    if not root.is_dir():
        findings.append(Finding(
            rule="rw_missing_root",
            severity="error",
            path=str(engine_root),
            line=None,
            message=f"Engine root directory does not exist: {engine_root}",
            detail={},
        ))
        return {"ok": False, "files_scanned": 0, "allowlisted_mentions": [], "findings": [f.to_dict() for f in findings]}

    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        current_dir = Path(dirpath)
        rel_dir = _rel_posix(current_dir, root)

        if rel_dir != "." and _is_hard_forbidden_rw_path(rel_dir):
            dir_hits = _match_rw(current_dir.name)
            if dir_hits:
                findings.append(Finding(
                    rule="rw_path_leak",
                    severity="error",
                    path=rel_dir,
                    line=None,
                    message=f"Forbidden Rusted Warfare directory name in engine: {rel_dir}",
                    detail={"matches": dir_hits},
                ))

        for filename in sorted(filenames):
            file_path = current_dir / filename
            if file_path.is_symlink() and not file_path.exists():
                continue
            rel = _rel_posix(file_path, root)
            hard_forbidden = _is_hard_forbidden_rw_path(rel)
            is_allowlisted = (not hard_forbidden) and _matches_any_glob(rel, allowlist)

            fname_hits = _match_rw(filename)
            if fname_hits and not is_allowlisted:
                findings.append(Finding(
                    rule="rw_path_leak",
                    severity="error",
                    path=rel,
                    line=None,
                    message=f"Forbidden Rusted Warfare filename: {rel}",
                    detail={"matches": fname_hits, "hard_forbidden": hard_forbidden},
                ))

            if filename in ("Cargo.toml", "Cargo.lock"):
                files_scanned += 1
                raw_text = _read_text_if_not_binary(file_path) or ""
                rule = "rw_dependency_leak" if filename == "Cargo.toml" else "rw_lockfile_leak"
                for lineno, line_text in enumerate(raw_text.splitlines(), 1):
                    hits = _match_rw(line_text)
                    if hits:
                        findings.append(Finding(
                            rule=rule,
                            severity="error",
                            path=rel,
                            line=lineno,
                            message=f"Rusted Warfare reference in {rel}:{lineno}",
                            detail={"matches": hits, "snippet": line_text.strip()[:200]},
                        ))
                continue

            text = _read_text_if_not_binary(file_path)
            if text is None:
                continue
            files_scanned += 1
            for lineno, line_text in enumerate(text.splitlines(), 1):
                hits = _match_rw(line_text)
                if not hits:
                    continue
                if is_allowlisted:
                    allowlisted_mentions.append({"path": rel, "line": lineno, "matches": hits})
                else:
                    rule = "rw_source_leak" if hard_forbidden else "rw_reference_leak"
                    findings.append(Finding(
                        rule=rule,
                        severity="error",
                        path=rel,
                        line=lineno,
                        message=f"Forbidden Rusted Warfare reference in {rel}:{lineno}",
                        detail={"matches": hits, "hard_forbidden": hard_forbidden, "snippet": line_text.strip()[:200]},
                    ))

    for label, tpath in tree_files:
        raw_tree = _read_text_if_not_binary(tpath)
        if raw_tree is None:
            continue
        for lineno, line_text in enumerate(raw_tree.splitlines(), 1):
            hits = _match_rw(line_text)
            if hits:
                findings.append(Finding(
                    rule="rw_cargo_tree_leak",
                    severity="error",
                    path=str(tpath),
                    line=lineno,
                    message=f"Rusted Warfare reference in cargo tree ({label}) line {lineno}",
                    detail={"label": label, "matches": hits, "snippet": line_text.strip()[:200]},
                ))

    return {
        "ok": len(findings) == 0,
        "files_scanned": files_scanned,
        "allowlisted_mentions": allowlisted_mentions,
        "findings": [f.to_dict() for f in findings],
    }


def _discover_generic_crate_dirs(
    engine_root: Path,
    *,
    generic_crates: Sequence[str] | None = None,
    excluded_scene_crates: frozenset[str] = DEFAULT_SCENE_CRATES,
) -> list[Path]:
    dirs: list[Path] = []
    crates_dir = engine_root / "crates"
    if not crates_dir.is_dir():
        return dirs
    for child in sorted(crates_dir.iterdir()):
        if not child.is_dir() or child.name in SKIP_DIRS:
            continue
        if not ((child / "Cargo.toml").is_file() or (child / "src").is_dir()):
            continue
        if generic_crates is not None:
            pkg_name = child.name
            toml_path = child / "Cargo.toml"
            if toml_path.is_file():
                try:
                    pkg_name = tomllib.loads(toml_path.read_text(encoding="utf-8")).get("package", {}).get("name", child.name)
                except (OSError, tomllib.TOMLDecodeError):
                    pass
            if any(fnmatch.fnmatch(child.name, pat) or fnmatch.fnmatch(pkg_name, pat) for pat in generic_crates):
                dirs.append(child)
        else:
            if child.name not in excluded_scene_crates:
                dirs.append(child)
    return dirs


def _scan_rust_file_for_game_terms(rel_path: str, raw_text: str) -> list[Finding]:
    findings: list[Finding] = []
    for lineno, line_text in enumerate(raw_text.splitlines(), 1):
        for term, regex in GAME_TERMS_STRICT_ALL:
            if regex.search(line_text):
                findings.append(Finding(
                    rule="game_rule_leak",
                    severity="error",
                    path=rel_path,
                    line=lineno,
                    message=f"Game-specific term '{term}' leaked into generic engine crate ({rel_path}:{lineno})",
                    detail={"term": term, "kind": "strict_match", "snippet": line_text.strip()[:200]},
                ))

    code_only, string_literals = strip_rust_comments(raw_text, strip_strings=True)
    seen_line_terms: set[tuple[int, str]] = {(f.line or 0, str(f.detail.get("term", "")).lower()) for f in findings}

    for lineno, line_text in enumerate(code_only.splitlines(), 1):
        for ident_match in IDENT_RE.finditer(line_text):
            ident = ident_match.group(0)
            tokens = _split_ident_tokens(ident)
            for tok in tokens:
                if tok in GAME_SINGLE_TOKENS and (lineno, tok) not in seen_line_terms:
                    seen_line_terms.add((lineno, tok))
                    findings.append(Finding(
                        rule="game_rule_leak",
                        severity="error",
                        path=rel_path,
                        line=lineno,
                        message=f"Game-specific identifier token '{tok}' (in '{ident}') leaked into generic engine crate",
                        detail={"term": tok, "identifier": ident, "kind": "code_identifier", "snippet": line_text.strip()[:200]},
                    ))
            for a, b in zip(tokens, tokens[1:]):
                if (a, b) in GAME_TOKEN_PAIRS:
                    pair_name = f"{a}_{b}"
                    if (lineno, pair_name) not in seen_line_terms:
                        seen_line_terms.add((lineno, pair_name))
                        findings.append(Finding(
                            rule="game_rule_leak",
                            severity="error",
                            path=rel_path,
                            line=lineno,
                            message=f"Game-specific compound identifier '{pair_name}' (in '{ident}') leaked into generic engine crate",
                            detail={"term": pair_name, "identifier": ident, "kind": "code_identifier_pair", "snippet": line_text.strip()[:200]},
                        ))

    for lineno, text in string_literals:
        for m in GAME_STRING_LITERAL_RE.finditer(text):
            term = m.group(1).lower()
            if (lineno, term) not in seen_line_terms:
                seen_line_terms.add((lineno, term))
                findings.append(Finding(
                    rule="game_rule_leak",
                    severity="error",
                    path=rel_path,
                    line=lineno,
                    message=f"Game-specific string literal term '{m.group(1)}' leaked into generic engine crate",
                    detail={"term": m.group(1), "kind": "string_literal", "snippet": text[:200]},
                ))
    return findings


def check_game_rule_leak(
    engine_root: Path,
    *,
    generic_crates: Sequence[str] | None = None,
    excluded_scene_crates: frozenset[str] = DEFAULT_SCENE_CRATES,
) -> dict[str, Any]:
    """Verify zero game-specific rules leak into ANY generic engine crate (including new R8 crates)."""
    root = engine_root.resolve()
    findings: list[Finding] = []
    scanned_crates: list[str] = []

    crate_dirs = _discover_generic_crate_dirs(
        root,
        generic_crates=generic_crates,
        excluded_scene_crates=excluded_scene_crates,
    )

    targets: list[tuple[str, Path]] = []
    if generic_crates is None and (root / "src").is_dir():
        targets.append(("simivo (root)", root))
    for cdir in crate_dirs:
        targets.append((cdir.name, cdir))

    for label, crate_dir in targets:
        scanned_crates.append(label)
        manifest_path = crate_dir / "Cargo.toml"
        if manifest_path.is_file():
            rel = _rel_posix(manifest_path, root)
            raw = _read_text_if_not_binary(manifest_path) or ""
            for lineno, line_text in enumerate(raw.splitlines(), 1):
                for m in GAME_STRING_LITERAL_RE.finditer(line_text):
                    term = m.group(1)
                    findings.append(Finding(
                        rule="game_rule_leak",
                        severity="error",
                        path=rel,
                        line=lineno,
                        message=f"Game-specific term '{term}' found in generic crate manifest {rel}:{lineno}",
                        detail={"term": term, "kind": "manifest", "snippet": line_text.strip()[:200]},
                    ))
        src_dir = crate_dir / "src"
        if src_dir.is_dir():
            for rs_file in sorted(src_dir.rglob("*.rs")):
                raw = _read_text_if_not_binary(rs_file)
                if raw is None:
                    continue
                rel = _rel_posix(rs_file, root)
                findings.extend(_scan_rust_file_for_game_terms(rel, raw))

    return {
        "ok": len(findings) == 0,
        "scanned_crates": scanned_crates,
        "findings": [f.to_dict() for f in findings],
    }


def run_audit(
    *,
    engine_root: Path,
    game_root: Path | None = None,
    tree_all: Sequence[Path] = (),
    tree_no_default: Sequence[Path] = (),
    tree_native: Sequence[Path] = (),
    pure_sim_crates: Sequence[str] = ("simivo",),
    dual_consumers: Sequence[tuple[str, Sequence[Path]]] = (),
    rw_allowlist: Sequence[str] = DEFAULT_RW_ALLOWLIST,
    generic_crates: Sequence[str] | None = None,
    allow_git_deps: Sequence[str] = (),
    expected_r5_sha: str | None = None,
    expected_r8_sha: str | None = None,
    require_r8_pin: bool = False,
    verify_single_core_flag: bool = False,
    expected_core_path: Path | None = None,
) -> dict[str, Any]:
    """Run all Simivo R8 Bevy reuse, license, pure-sim isolation, R8 crate boundary, cross-repo pin, dual-consumer, and independence audits."""
    checks: dict[str, Any] = {}
    all_findings: list[dict[str, Any]] = []

    all_trees: list[tuple[str, Path]] = [
        *[("tree-all", p) for p in tree_all],
        *[("tree-no-default", p) for p in tree_no_default],
        *[("tree-native", p) for p in tree_native],
    ]

    bevy_res = check_single_embedded_bevy(
        engine_root,
        tree_files=all_trees,
        game_root=game_root,
        allow_git_deps=allow_git_deps,
    )
    checks["single_embedded_bevy"] = bevy_res
    all_findings.extend(bevy_res["findings"])

    lic_res = check_upstream_licenses(engine_root)
    checks["upstream_licenses"] = lic_res
    all_findings.extend(lic_res["findings"])

    iso_res = check_pure_sim_isolation(
        engine_root,
        tree_no_default=tree_no_default,
        tree_native=tree_native,
        pure_sim_crates=pure_sim_crates,
    )
    checks["pure_sim_isolation"] = iso_res
    all_findings.extend(iso_res["findings"])

    r8_roots: list[Path] = [engine_root]
    if game_root is not None and (game_root / ".engine-r8").exists():
        r8_roots.append((game_root / ".engine-r8").resolve())
    r8_bound_res = check_r8_crate_boundaries(r8_roots)
    checks["r8_crate_boundaries"] = r8_bound_res
    all_findings.extend(r8_bound_res["findings"])

    if game_root is not None and (
        require_r8_pin
        or expected_r5_sha is not None
        or expected_r8_sha is not None
        or (game_root / ".engine").exists()
        or (game_root / ".engine").is_symlink()
        or (game_root / ".engine-r8").exists()
        or (game_root / ".engine-r8").is_symlink()
    ):
        pin_res = check_r8_cross_repo_pin(
            game_root,
            expected_r5_sha=expected_r5_sha,
            expected_r8_sha=expected_r8_sha,
            require_r8_pin=require_r8_pin,
        )
        checks["r8_cross_repo_pin"] = pin_res
        all_findings.extend(pin_res["findings"])

    if verify_single_core_flag:
        sc_res = verify_single_core(
            tree_files=all_trees,
            engine_root=engine_root,
            game_root=game_root,
            expected_core_path=expected_core_path,
        )
        checks["single_core"] = sc_res
        all_findings.extend(sc_res["findings"])

    if dual_consumers:
        dc_results = []
        for target_crate, paths in dual_consumers:
            res = check_dual_consumer(target_crate, paths)
            dc_results.append(res)
            all_findings.extend(res["findings"])
        checks["dual_consumer"] = {
            "ok": all(r["ok"] for r in dc_results),
            "targets": dc_results,
        }

    rw_res = check_rw_independence(engine_root, allowlist=rw_allowlist, tree_files=all_trees)
    checks["rw_independence"] = rw_res
    all_findings.extend(rw_res["findings"])

    leak_res = check_game_rule_leak(engine_root, generic_crates=generic_crates)
    checks["game_rule_leak"] = leak_res
    all_findings.extend(leak_res["findings"])

    summary = {
        name: {
            "ok": res["ok"],
            "finding_count": (
                sum(len(t["findings"]) for t in res["targets"])
                if name == "dual_consumer"
                else len(res["findings"])
            ),
        }
        for name, res in checks.items()
    }
    return {
        "schema_version": SCHEMA_VERSION,
        "ok": len(all_findings) == 0,
        "engine_root": str(engine_root.resolve()),
        "summary": summary,
        "checks": checks,
        "findings": all_findings,
    }


def _parse_dual_consumer_spec(spec: str) -> tuple[str, list[Path]]:
    parts = spec.split(":")
    if len(parts) < 3 or not parts[0].strip():
        raise argparse.ArgumentTypeError(
            "Expected --dual-consumer in format '<crate>:<consumer_path_1>:<consumer_path_2>[:...]'"
        )
    return parts[0].strip(), [Path(p) for p in parts[1:]]


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Offline auditor for Simivo R8 single embedded Bevy, upstream licenses, "
            "pure-sim isolation, R8 crate boundaries, cross-repo .engine/.engine-r8 pinning, "
            "single simivo-core verification, dual-gameplay API consumption, RW independence, and game-rule leaks."
        )
    )
    parser.add_argument("--engine-root", required=True, type=Path, help="Path to Simivo engine repository/worktree root")
    parser.add_argument("--game-root", type=Path, default=None, help="Optional path to game consumer repository root")
    parser.add_argument("--tree-all", action="append", type=Path, default=[], help="Path to `cargo tree --all-features` output (repeatable)")
    parser.add_argument("--tree-no-default", action="append", type=Path, default=[], help="Path to `cargo tree --no-default-features` output for pure-sim isolation (repeatable)")
    parser.add_argument("--tree-native", action="append", type=Path, default=[], help="Path to native std-only `cargo tree` output (repeatable)")
    parser.add_argument(
        "--pure-sim-crate",
        action="append",
        default=None,
        help="Workspace crate name(s) whose non-optional deps must exclude Bevy and hardware crates (default: simivo)",
    )
    parser.add_argument(
        "--dual-consumer",
        action="append",
        type=_parse_dual_consumer_spec,
        default=[],
        help="Verify dual consumption: '<crate>:<consumer_path_1>:<consumer_path_2>' (repeatable)",
    )
    parser.add_argument("--expected-r5-sha", default=None, help="Expected git commit SHA for game `.engine` R5 pin (e.g. 940c095...)")
    parser.add_argument("--expected-r8-sha", default=None, help="Expected git commit SHA for game `.engine-r8` R8 pin")
    parser.add_argument("--require-r8-pin", action="store_true", help="Require `.engine-r8` symlink and `tools/r8-modules.sha256` (including Cargo.toml)")
    parser.add_argument("--verify-single-core", action="store_true", help="Enforce full-edge single `simivo-core` from `.engine/crates/core` and zero-core R7/R8 crates")
    parser.add_argument("--expected-core-path", type=Path, default=None, help="Optional explicit expected resolved path for `simivo-core`")
    parser.add_argument(
        "--rw-allowlist",
        action="append",
        default=None,
        help="Glob pattern (relative to engine root) allowed to mention Rusted Warfare in docs/audit specs (never applies to crates/, src/, Cargo.toml, Cargo.lock)",
    )
    parser.add_argument(
        "--generic-crates",
        nargs="+",
        default=None,
        help="Optional explicit list/glob of generic engine crate names to audit for game-rule leakage",
    )
    parser.add_argument(
        "--allow-git-dep",
        action="append",
        default=[],
        help="Explicitly allow a non-Bevy git dependency by crate name (never allows Bevy git deps)",
    )
    parser.add_argument("--out", type=Path, default=None, help="Optional output path for JSON report")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    rw_allowlist = tuple(args.rw_allowlist) if args.rw_allowlist is not None else DEFAULT_RW_ALLOWLIST
    pure_sim_crates = tuple(args.pure_sim_crate) if args.pure_sim_crate is not None else ("simivo",)

    report = run_audit(
        engine_root=args.engine_root,
        game_root=args.game_root,
        tree_all=args.tree_all,
        tree_no_default=args.tree_no_default,
        tree_native=args.tree_native,
        pure_sim_crates=pure_sim_crates,
        dual_consumers=args.dual_consumer,
        rw_allowlist=rw_allowlist,
        generic_crates=args.generic_crates,
        allow_git_deps=args.allow_git_dep,
        expected_r5_sha=args.expected_r5_sha,
        expected_r8_sha=args.expected_r8_sha,
        require_r8_pin=args.require_r8_pin,
        verify_single_core_flag=args.verify_single_core,
        expected_core_path=args.expected_core_path,
    )

    payload = json.dumps(report, indent=2, ensure_ascii=False)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(payload + "\n", encoding="utf-8")
    print(payload)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
