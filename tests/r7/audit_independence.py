#!/usr/bin/env python3
"""Simivo R7 independence, boundary, dual-consumer, anti-fallback, and provenance auditor.

Pure Python 3 standard library (3.11+). Usable both as a CLI tool (emitting structured JSON
and exiting non-zero on any finding) and as an importable Python module.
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
from typing import Any, Iterable, Sequence

SCHEMA_VERSION = "r7-independence-audit/1"

R7_ENGINE_CRATES: dict[str, dict[str, Any]] = {
    "simivo-navigation": {
        "dir": "crates/navigation",
        "allowed_normal_deps": frozenset({"simivo-spatial"}),
    },
    "simivo-physics": {
        "dir": "crates/physics",
        "allowed_normal_deps": frozenset({"serde"}),
    },
    "simivo-ai": {
        "dir": "crates/ai",
        "allowed_normal_deps": frozenset(),
    },
}

HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

DEFAULT_RW_ALLOWLIST: tuple[str, ...] = (
    "AGENTS.md",
    "docs/**",
    "tests/r7/**",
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

# Patterns identifying Rusted Warfare references, crates, paths, or copied identifiers.
RW_PATTERNS: tuple[tuple[str, re.Pattern[str]], ...] = (
    ("rusted_warfare", re.compile(r"rusted[\s_-]*warfare", re.IGNORECASE)),
    ("rusted_warfare_zh", re.compile(r"铁锈战争")),
    ("corroding_games", re.compile(r"corroding[\s_.-]*games", re.IGNORECASE)),
    ("rw_prefixed_crate_or_id", re.compile(r"\brw[-_](?:rust|units|bridge|adapter|assets|data|compat)\b", re.IGNORECASE)),
    ("simivo_rw", re.compile(r"\bsimivo[-_]rw\b", re.IGNORECASE)),
)

# Unmistakable Ember Basin / game-specific multi-word or domain terms (checked in code, comments, and manifests).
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

# Single-word game-specific identifiers (checked in Cargo.toml, code identifiers via token split, and string literals).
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

# Adjacent token pairs for CamelCase/snake_case compound identifiers (e.g. EmberBasinRules, AntiArmorShot).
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

CARDINAL_DIRS: tuple[tuple[int, int], ...] = (
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0),
)
TUPLE_INT_PAIR_RE = re.compile(r"\(\s*(-?\d+)\s*,\s*(-?\d+)\s*\)")

FALLBACK_FUNC_CALL_RE = re.compile(
    r"\b(?:fallback_path|fallback_route|bfs_path|local_bfs|grid_bfs|legacy_path|manual_bfs)\s*\("
)
FALLBACK_CHAIN_RE = re.compile(
    r"(?:\.or_else\s*\(|\.unwrap_or_else\s*\(|None\s*=>|Err\s*\([^)]*\)\s*=>)[^;{}]{0,220}"
    r"\b(?:route::|bfs|fallback|local_path|grid_bfs|legacy_path)\b",
    re.DOTALL,
)
ROUTE_PATH_CALL_RE = re.compile(r"\broute::path\s*\(")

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


def _is_hard_forbidden_rw_path(rel_posix: str) -> bool:
    """Paths where Rusted Warfare mentions are NEVER permitted, even if allowlisted."""
    parts = Path(rel_posix).parts
    if not parts:
        return False
    if parts[0] in ("crates", "src"):
        return True
    if parts[-1] in ("Cargo.toml", "Cargo.lock"):
        return True
    return False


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
    """Strip Rust line/block comments (preserving newlines) and optionally extract string literals.

    Returns (sanitized_code, string_literals) where string_literals is a list of (1-based line, text).
    """
    out: list[str] = []
    strings: list[tuple[int, str]] = []
    n = len(source)
    i = 0
    line = 1

    while i < n:
        ch = source[i]
        nxt = source[i + 1] if i + 1 < n else ""

        # Line comment // ...
        if ch == "/" and nxt == "/":
            i += 2
            while i < n and source[i] != "\n":
                i += 1
            continue

        # Nested block comment /* ... */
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

        # Raw string literal r"...", r#"..."#, br#"..."#, cr#"..."#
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

        # Normal string literal "..." or b"..." or c"..."
        str_prefix = 0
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

        # Char literal 'x' or '\x' or b'x' (distinguished from lifetimes like 'a or 'static)
        char_prefix = 0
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
        # Skip subsequent attributes #[...]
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
        # Find opening '{' or terminating ';'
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


def _iter_dependency_tables(manifest_data: dict[str, Any]) -> Iterable[tuple[str, str, Any]]:
    """Yield (section_name, dep_key, dep_spec) for all dependency tables in Cargo.toml."""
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
    cargo_tree_path: Path | None = None,
) -> dict[str, Any]:
    """Verify zero Rusted Warfare references, dependencies, or copied identifiers in engine_root."""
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
        return {
            "ok": False,
            "files_scanned": 0,
            "allowlisted_mentions": [],
            "findings": [f.to_dict() for f in findings],
        }

    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
        current_dir = Path(dirpath)
        rel_dir = _rel_posix(current_dir, root)

        # Flag suspicious directory names inside crates/ or src/.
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

            # Check filename itself.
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

            # Structured Cargo.toml dependency check.
            if filename == "Cargo.toml":
                files_scanned += 1
                raw_text = _read_text_if_not_binary(file_path) or ""
                try:
                    data = tomllib.loads(raw_text)
                except tomllib.TOMLDecodeError as exc:
                    findings.append(Finding(
                        rule="rw_manifest_parse_error",
                        severity="error",
                        path=rel,
                        line=None,
                        message=f"Failed to parse Cargo.toml: {exc}",
                        detail={},
                    ))
                    data = {}
                pkg_name = str(data.get("package", {}).get("name", ""))
                if _match_rw(pkg_name):
                    findings.append(Finding(
                        rule="rw_dependency_leak",
                        severity="error",
                        path=rel,
                        line=None,
                        message=f"Package name references Rusted Warfare: {pkg_name}",
                        detail={"package": pkg_name},
                    ))
                for section, dep_key, spec in _iter_dependency_tables(data):
                    dep_pkg = spec.get("package", dep_key) if isinstance(spec, dict) else dep_key
                    dep_path = spec.get("path", "") if isinstance(spec, dict) else ""
                    dep_git = spec.get("git", "") if isinstance(spec, dict) else ""
                    for label, val in (("dep_key", dep_key), ("package", dep_pkg), ("path", dep_path), ("git", dep_git)):
                        hits = _match_rw(str(val))
                        if hits:
                            findings.append(Finding(
                                rule="rw_dependency_leak",
                                severity="error",
                                path=rel,
                                line=None,
                                message=f"Cargo.toml {section} contains Rusted Warfare reference ({label}={val!r})",
                                detail={"section": section, "field": label, "value": str(val), "matches": hits},
                            ))
                for lineno, line_text in enumerate(raw_text.splitlines(), 1):
                    hits = _match_rw(line_text)
                    if hits:
                        findings.append(Finding(
                            rule="rw_dependency_leak",
                            severity="error",
                            path=rel,
                            line=lineno,
                            message=f"Rusted Warfare mention in Cargo.toml line {lineno}",
                            detail={"matches": hits, "snippet": line_text.strip()[:200]},
                        ))
                continue

            # Structured Cargo.lock check.
            if filename == "Cargo.lock":
                files_scanned += 1
                raw_text = _read_text_if_not_binary(file_path) or ""
                try:
                    lock_data = tomllib.loads(raw_text)
                except tomllib.TOMLDecodeError:
                    lock_data = {}
                for pkg in lock_data.get("package", []):
                    for field in ("name", "source"):
                        val = str(pkg.get(field, ""))
                        hits = _match_rw(val)
                        if hits:
                            findings.append(Finding(
                                rule="rw_lockfile_leak",
                                severity="error",
                                path=rel,
                                line=None,
                                message=f"Cargo.lock package references Rusted Warfare ({field}={val!r})",
                                detail={"package": pkg.get("name"), "field": field, "value": val, "matches": hits},
                            ))
                    for dep in pkg.get("dependencies", []):
                        hits = _match_rw(str(dep))
                        if hits:
                            findings.append(Finding(
                                rule="rw_lockfile_leak",
                                severity="error",
                                path=rel,
                                line=None,
                                message=f"Cargo.lock dependency references Rusted Warfare: {dep}",
                                detail={"package": pkg.get("name"), "dependency": str(dep), "matches": hits},
                            ))
                for lineno, line_text in enumerate(raw_text.splitlines(), 1):
                    hits = _match_rw(line_text)
                    if hits:
                        findings.append(Finding(
                            rule="rw_lockfile_leak",
                            severity="error",
                            path=rel,
                            line=lineno,
                            message=f"Rusted Warfare mention in Cargo.lock line {lineno}",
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
                    allowlisted_mentions.append({
                        "path": rel,
                        "line": lineno,
                        "matches": hits,
                    })
                else:
                    rule = "rw_source_leak" if hard_forbidden else "rw_reference_leak"
                    findings.append(Finding(
                        rule=rule,
                        severity="error",
                        path=rel,
                        line=lineno,
                        message=f"Forbidden Rusted Warfare reference in {rel}:{lineno}",
                        detail={
                            "matches": hits,
                            "hard_forbidden": hard_forbidden,
                            "snippet": line_text.strip()[:200],
                        },
                    ))

    if cargo_tree_path is not None:
        tree_text = _read_text_if_not_binary(cargo_tree_path)
        if tree_text is None:
            findings.append(Finding(
                rule="rw_cargo_tree_unreadable",
                severity="error",
                path=str(cargo_tree_path),
                line=None,
                message=f"Could not read cargo tree file: {cargo_tree_path}",
                detail={},
            ))
        else:
            for lineno, line_text in enumerate(tree_text.splitlines(), 1):
                hits = _match_rw(line_text)
                if hits:
                    findings.append(Finding(
                        rule="rw_cargo_tree_leak",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=lineno,
                        message=f"Rusted Warfare reference in cargo tree line {lineno}",
                        detail={"matches": hits, "snippet": line_text.strip()[:200]},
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
    """Discover generic engine crate directories (including root src/ if present)."""
    dirs: list[Path] = []
    crates_dir = engine_root / "crates"
    if crates_dir.is_dir():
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
                if any(
                    fnmatch.fnmatch(child.name, pat) or fnmatch.fnmatch(pkg_name, pat)
                    for pat in generic_crates
                ):
                    dirs.append(child)
            else:
                if child.name not in excluded_scene_crates:
                    dirs.append(child)
    return dirs


def _scan_rust_file_for_game_terms(rel_path: str, raw_text: str) -> list[Finding]:
    findings: list[Finding] = []
    # 1. Strict Ember Basin / domain-specific terms across the entire file (including comments).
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

    # 2. Code-level identifiers (comments and strings stripped) using CamelCase/snake_case token split.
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

    # 3. String literals inside Rust code.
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
    """Verify zero Ember Basin / game-specific rules leak into generic engine crates."""
    root = engine_root.resolve()
    findings: list[Finding] = []
    scanned_crates: list[str] = []

    crate_dirs = _discover_generic_crate_dirs(
        root,
        generic_crates=generic_crates,
        excluded_scene_crates=excluded_scene_crates,
    )

    # Also check root crate src/ and root Cargo.toml when scanning default engine root.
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
    """Check consumer Cargo.toml for normal (non-dev-only) dependency on target_crate."""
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
    """Inspect production Rust source files under consumer_dir/src for genuine API usage."""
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
                file_bound_symbols.update(syms)
                if wildcard and not is_pub:
                    file_has_wildcard = True
                if not is_pub:
                    file_has_non_reexport_import = True

        for m in extern_stmt_re.finditer(prod_code):
            lineno = prod_code[: m.start()].count("\n") + 1
            alias = m.group("alias")
            use_spans.append((m.start(), m.end()))
            imports_found.append({
                "file": rel,
                "line": lineno,
                "crate": m.group("crate"),
                "symbols": [] if alias in (None, "_") else [alias],
                "wildcard": False,
                "underscore_only": alias == "_",
                "is_pub_reexport": bool(m.group("pub")),
            })

        # Remove use/extern statements to examine executable/type body code.
        body_chars = list(prod_code)
        for s, e in use_spans:
            for idx in range(s, e):
                if body_chars[idx] != "\n":
                    body_chars[idx] = " "
        body_code = "".join(body_chars)

        # Direct path calls like `simivo_nav::NavGrid::new(...)` in production body.
        for m in direct_path_re.finditer(body_code):
            lineno = body_code[: m.start()].count("\n") + 1
            usage_sites.append({
                "file": rel,
                "line": lineno,
                "kind": "direct_path",
                "symbol": m.group(0),
            })

        # References to symbols imported via `use simivo_nav::{...};` in production body.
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

        # Wildcard `use simivo_nav::*;`: require non-trivial call/type expression inside a fn/impl body.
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
    """Verify at least two distinct gameplay consumers depend on and genuinely use target_crate."""
    findings: list[Finding] = []
    consumer_reports: list[dict[str, Any]] = []

    if len(consumer_paths) < 2:
        findings.append(Finding(
            rule="dual_consumer_insufficient_count",
            severity="error",
            path=target_crate,
            line=None,
            message=f"Dual-consumer check for '{target_crate}' requires at least 2 consumer paths, got {len(consumer_paths)}",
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
            consumer_reports.append({
                "path": str(raw_path),
                "passed": False,
                "reason": "missing_path",
            })
            continue

        resolved = cpath.resolve()
        if resolved in resolved_seen:
            findings.append(Finding(
                rule="dual_consumer_not_distinct",
                severity="error",
                path=str(resolved),
                line=None,
                message=f"Dual-consumer paths resolve to the same crate directory: {resolved}",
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
                message=f"Consumer '{pkg_name or resolved.name}' does not depend on '{target_crate}' in Cargo.toml",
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
                        f"Consumer '{pkg_name or resolved.name}' mentions '{target_crate}' only in "
                        "comments, #[cfg(test)], or unused/stub imports without real API usage"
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
                    message=f"Consumer '{pkg_name or resolved.name}' has no production `use` or API call to '{target_crate}'",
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


def _has_grid_step_table(code: str) -> bool:
    """Detect 4-way or 8-way cardinal grid offset tuples in Rust source."""
    pairs = {(int(a), int(b)) for a, b in TUPLE_INT_PAIR_RE.findall(code)}
    return all(d in pairs for d in CARDINAL_DIRS)


def _has_queue_traversal(code: str) -> bool:
    """Detect BFS/Dijkstra/A* frontier queue traversal patterns."""
    return bool(
        re.search(r"\bVecDeque\b", code)
        or re.search(r"\bBinaryHeap\b", code)
        or (re.search(r"\bwhile\s+head\s*<\s*tail\b", code) and re.search(r"\bqueue\s*\[", code))
        or (re.search(r"\.pop_front\s*\(", code) and re.search(r"\.push_back\s*\(", code))
    )


def _has_path_backtracking(code: str) -> bool:
    """Detect path parent-tracking / route reconstruction (distinguishing from component flood-fill)."""
    has_parent = bool(re.search(r"\b(?:parent|came_from|predecessor|prev_cell)\s*\[", code))
    has_reconstruct = bool(
        re.search(r"\.push_front\s*\(", code)
        or re.search(r"\bwhile\s+cursor\s*!=", code)
        or re.search(r"\breconstruct_path\b", code)
        or (has_parent and re.search(r"\.reverse\s*\(\s*\)", code))
    )
    return has_parent and has_reconstruct


def check_anti_fallback(match_src_dir: Path) -> dict[str, Any]:
    """Audit simivo-rts/crates/match/src/ for hand-rolled BFS pathfinding or fallback wiring."""
    src_dir = match_src_dir.resolve()
    findings: list[Finding] = []
    files_checked: list[str] = []
    hand_rolled_route_files: set[str] = set()

    if not src_dir.is_dir():
        findings.append(Finding(
            rule="anti_fallback_missing_dir",
            severity="error",
            path=str(match_src_dir),
            line=None,
            message=f"Match source directory does not exist: {match_src_dir}",
            detail={},
        ))
        return {"ok": False, "files_checked": [], "findings": [f.to_dict() for f in findings]}

    rs_files = sorted(src_dir.rglob("*.rs"))
    prod_by_file: dict[str, str] = {}

    for rs_file in rs_files:
        raw = _read_text_if_not_binary(rs_file)
        if raw is None:
            continue
        rel = _rel_posix(rs_file, src_dir)
        files_checked.append(rel)
        no_comments, _ = strip_rust_comments(raw, strip_strings=True)
        prod_code = strip_cfg_test_blocks(no_comments)
        prod_by_file[rel] = prod_code

        # 1. Detect hand-rolled grid BFS / Dijkstra / A* pathfinder in any match source file.
        has_steps = _has_grid_step_table(prod_code)
        has_queue = _has_queue_traversal(prod_code)
        has_backtrack = _has_path_backtracking(prod_code)
        if has_steps and has_queue and has_backtrack:
            hand_rolled_route_files.add(rel)
            first_line = 1
            for lineno, line_text in enumerate(prod_code.splitlines(), 1):
                if re.search(r"\b(?:fn\s+\w*(?:path|route|bfs)\w*|STEPS|VecDeque|parent\s*\[)\b", line_text):
                    first_line = lineno
                    break
            findings.append(Finding(
                rule="anti_fallback_hand_rolled_bfs",
                severity="error",
                path=rel,
                line=first_line,
                message=(
                    f"Hand-rolled grid BFS/pathfinder detected in {rel} "
                    "(cardinal step loop + queue traversal + parent path reconstruction)"
                ),
                detail={
                    "has_grid_steps": has_steps,
                    "has_queue_traversal": has_queue,
                    "has_path_backtracking": has_backtrack,
                },
            ))

    # 2. Detect explicit fallback wiring or calls to hand-rolled route::path.
    for rel, prod_code in prod_by_file.items():
        for m in FALLBACK_FUNC_CALL_RE.finditer(prod_code):
            lineno = prod_code[: m.start()].count("\n") + 1
            findings.append(Finding(
                rule="anti_fallback_wiring",
                severity="error",
                path=rel,
                line=lineno,
                message=f"Explicit fallback/BFS pathfinding call '{m.group(0).strip()}' detected in {rel}:{lineno}",
                detail={"call": m.group(0).strip()},
            ))

        for m in FALLBACK_CHAIN_RE.finditer(prod_code):
            lineno = prod_code[: m.start()].count("\n") + 1
            findings.append(Finding(
                rule="anti_fallback_wiring",
                severity="error",
                path=rel,
                line=lineno,
                message=f"Fallback branch to local/BFS router when engine nav returns None/Err in {rel}:{lineno}",
                detail={"snippet": " ".join(m.group(0).split())[:200]},
            ))

        if "route.rs" in hand_rolled_route_files:
            for m in ROUTE_PATH_CALL_RE.finditer(prod_code):
                lineno = prod_code[: m.start()].count("\n") + 1
                findings.append(Finding(
                    rule="anti_fallback_route_call",
                    severity="error",
                    path=rel,
                    line=lineno,
                    message=f"Caller {rel}:{lineno} invokes hand-rolled route::path()",
                    detail={"callee": "route::path"},
                ))

    return {
        "ok": len(findings) == 0,
        "files_checked": files_checked,
        "hand_rolled_route_files": sorted(hand_rolled_route_files),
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


def parse_cargo_tree_text(text: str) -> list[dict[str, Any]]:
    """Parse `cargo tree` output (both tree-art and `--prefix none`) with ancestor hierarchy."""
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
        for group in PAREN_GROUP_RE.findall(rest):
            g = group.strip()
            if g == "*":
                is_dedup = True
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
            "raw": stripped,
        }
        entries.append(entry)
        stack.append((depth, entry))
    return entries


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
) -> dict[str, Any]:
    """Verify `<sha256>  <relative-path>` pin file (e.g. tools/engine.sha256, tools/r7-modules.sha256)."""
    info: dict[str, Any] = {
        "pin_file": str(pin_file),
        "base_dir": str(base_dir),
        "verified": 0,
        "total": 0,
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

    lines = [(idx, ln.strip()) for idx, ln in enumerate(raw.splitlines(), 1) if ln.strip() and not ln.lstrip().startswith("#")]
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
        rel_target = parts[1].strip()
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
                message=(
                    f"{label} pinned file hash mismatch for {rel_target}: "
                    f"expected {expected_sha}, got {actual_sha}"
                ),
                detail={
                    "label": label,
                    "rel_path": rel_target,
                    "expected_sha256": expected_sha,
                    "actual_sha256": actual_sha,
                },
            ))
        else:
            info["verified"] += 1
    return info


def _check_r7_crate_manifests(search_roots: Sequence[Path], findings: list[Finding]) -> dict[str, Any]:
    """Verify R7 crate manifests (simivo-navigation, simivo-physics, simivo-ai) have zero simivo-core dep and exact dep bounds."""
    checked: dict[str, Any] = {}
    seen_manifests: set[Path] = set()
    for root in search_roots:
        for crate_name, spec in R7_ENGINE_CRATES.items():
            manifest_path = root / spec["dir"] / "Cargo.toml"
            if not manifest_path.is_file():
                continue
            resolved = manifest_path.resolve()
            if resolved in seen_manifests:
                continue
            seen_manifests.add(resolved)
            raw = _read_text_if_not_binary(manifest_path) or ""
            try:
                data = tomllib.loads(raw)
            except tomllib.TOMLDecodeError as exc:
                findings.append(Finding(
                    rule="r7_crate_manifest_invalid",
                    severity="error",
                    path=str(manifest_path),
                    line=None,
                    message=f"Failed to parse {crate_name} Cargo.toml: {exc}",
                    detail={"crate": crate_name},
                ))
                continue

            normal_deps: set[str] = set()
            all_non_dev_deps: set[str] = set()
            for section, dep_key, dep_spec in _iter_dependency_tables(data):
                if section == "workspace.dependencies":
                    continue
                actual_pkg = dep_spec.get("package", dep_key) if isinstance(dep_spec, dict) else dep_key
                if section.endswith("dev-dependencies"):
                    continue
                all_non_dev_deps.add(actual_pkg)
                if section == "dependencies" or section.endswith(".dependencies"):
                    if not section.endswith("build-dependencies"):
                        normal_deps.add(actual_pkg)

            allowed = spec["allowed_normal_deps"]
            if "simivo-core" in all_non_dev_deps:
                findings.append(Finding(
                    rule="r7_crate_depends_on_simivo_core",
                    severity="error",
                    path=str(manifest_path),
                    line=None,
                    message=f"R7 crate '{crate_name}' must have ZERO dependency on simivo-core",
                    detail={"crate": crate_name, "dependencies": sorted(all_non_dev_deps)},
                ))
            extra_normal = sorted(normal_deps - allowed - {"simivo-core"})
            if extra_normal:
                findings.append(Finding(
                    rule="r7_crate_dependency_boundary_violation",
                    severity="error",
                    path=str(manifest_path),
                    line=None,
                    message=(
                        f"R7 crate '{crate_name}' has unexpected normal dependencies {extra_normal} "
                        f"(allowed: {sorted(allowed)} + std)"
                    ),
                    detail={"crate": crate_name, "unexpected_deps": extra_normal, "allowed_deps": sorted(allowed)},
                ))
            checked[f"{crate_name}@{resolved}"] = {
                "path": str(resolved),
                "normal_deps": sorted(normal_deps),
                "allowed_normal_deps": sorted(allowed),
            }
    return checked


def verify_single_core(
    *,
    cargo_tree_path: Path | None = None,
    lockfile_path: Path | None = None,
    engine_root: Path | None = None,
    game_root: Path | None = None,
    expected_core_path: Path | None = None,
    require_core_present: bool = True,
) -> dict[str, Any]:
    """Assert exactly ONE simivo-core resolves (from .engine/crates/core) and R7 crates have zero simivo-core dep."""
    findings: list[Finding] = []
    core_instances: dict[tuple[str, str], dict[str, Any]] = {}
    r7_core_leaks: list[dict[str, Any]] = []

    expected_resolved_core: Path | None = None
    forbidden_r7_resolved_core: Path | None = None
    if expected_core_path is not None:
        expected_resolved_core = expected_core_path.resolve()
    elif game_root is not None and (game_root / ".engine" / "crates" / "core").exists():
        expected_resolved_core = (game_root / ".engine" / "crates" / "core").resolve()
    if game_root is not None and (game_root / ".engine-r7" / "crates" / "core").exists():
        forbidden_r7_resolved_core = (game_root / ".engine-r7" / "crates" / "core").resolve()

    # 1. Inspect cargo tree hierarchy (if provided).
    tree_entries: list[dict[str, Any]] = []
    if cargo_tree_path is not None:
        tree_raw = _read_text_if_not_binary(cargo_tree_path)
        if tree_raw is None:
            findings.append(Finding(
                rule="single_core_cargo_tree_unreadable",
                severity="error",
                path=str(cargo_tree_path),
                line=None,
                message=f"Unable to read cargo tree file: {cargo_tree_path}",
                detail={},
            ))
        else:
            tree_entries = parse_cargo_tree_text(tree_raw)
            for e in tree_entries:
                if e["name"] == "simivo-core":
                    loc_key = e["local_path"] or e["git_url"] or "registry"
                    if e["local_path"]:
                        # Normalize symlink vs realpath when checking distinct resolved packages,
                        # while preserving raw path so `.engine` vs `.engine-r7` text is also auditable.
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
                            "lines": [],
                        }
                    core_instances[ident]["lines"].append(e["line"])

                    # Check whether any R7 crate is an ancestor of simivo-core in the tree.
                    leaking_ancestors = [a for a in e["ancestors"] if a in R7_ENGINE_CRATES]
                    if leaking_ancestors:
                        leak_info = {
                            "line": e["line"],
                            "r7_ancestors": leaking_ancestors,
                            "ancestors": e["ancestors"],
                            "raw": e["raw"],
                        }
                        r7_core_leaks.append(leak_info)
                        findings.append(Finding(
                            rule="r7_crate_depends_on_simivo_core",
                            severity="error",
                            path=str(cargo_tree_path),
                            line=e["line"],
                            message=(
                                f"R7 crate(s) {leaking_ancestors} depend on simivo-core "
                                f"in cargo tree line {e['line']}"
                            ),
                            detail=leak_info,
                        ))

            if require_core_present and len(core_instances) == 0:
                findings.append(Finding(
                    rule="single_core_missing",
                    severity="error",
                    path=str(cargo_tree_path),
                    line=None,
                    message="Expected exactly one simivo-core in cargo tree, found 0",
                    detail={},
                ))
            elif len(core_instances) > 1:
                findings.append(Finding(
                    rule="multiple_simivo_core_resolved",
                    severity="error",
                    path=str(cargo_tree_path),
                    line=None,
                    message=f"Multiple distinct simivo-core packages resolved ({len(core_instances)}); must be exactly 1",
                    detail={"instances": list(core_instances.values())},
                ))

            # Verify every resolved simivo-core comes from `.engine/crates/core` (never `.engine-r7`).
            for inst in core_instances.values():
                raw_p = inst["raw_path"] or ""
                norm_raw = raw_p.replace("\\", "/")
                res_p = Path(inst["resolved_path"]) if inst["raw_path"] else None

                wrong_source = False
                reason = ""
                if inst["git_url"] or not inst["raw_path"]:
                    wrong_source = True
                    reason = "simivo-core is not a local path from .engine/crates/core"
                elif ".engine-r7" in norm_raw:
                    wrong_source = True
                    reason = "simivo-core resolved from .engine-r7 instead of .engine/crates/core"
                elif expected_resolved_core is not None and res_p is not None and res_p.exists():
                    if res_p.resolve() != expected_resolved_core:
                        wrong_source = True
                        reason = f"resolved to {res_p.resolve()}, expected {expected_resolved_core}"
                elif (
                    forbidden_r7_resolved_core is not None
                    and res_p is not None
                    and res_p.exists()
                    and res_p.resolve() == forbidden_r7_resolved_core
                    and forbidden_r7_resolved_core != expected_resolved_core
                ):
                    wrong_source = True
                    reason = f"resolved to forbidden .engine-r7 core at {forbidden_r7_resolved_core}"
                elif not norm_raw.endswith(".engine/crates/core") and expected_resolved_core is None:
                    wrong_source = True
                    reason = f"path {raw_p!r} does not end with '.engine/crates/core'"

                if wrong_source:
                    findings.append(Finding(
                        rule="simivo_core_wrong_source",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=inst["lines"][0] if inst["lines"] else None,
                        message=f"simivo-core must resolve from .engine/crates/core: {reason}",
                        detail={**inst, "expected_core_path": str(expected_resolved_core) if expected_resolved_core else None},
                    ))

    # 2. Inspect Cargo.lock (explicit or game_root/Cargo.lock) for duplicate simivo-core and R7 -> core edges.
    eff_lock = lockfile_path
    if eff_lock is None and game_root is not None and (game_root / "Cargo.lock").is_file():
        eff_lock = game_root / "Cargo.lock"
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
                elif require_core_present and cargo_tree_path is None and lock_core_count == 0:
                    findings.append(Finding(
                        rule="single_core_missing",
                        severity="error",
                        path=str(eff_lock),
                        line=None,
                        message="Cargo.lock contains 0 simivo-core packages; expected 1",
                        detail={},
                    ))
                # Build dep graph across lockfile packages.
                dep_graph: dict[str, set[str]] = {}
                for p in pkgs:
                    pname = str(p.get("name", ""))
                    deps = {str(d).split()[0] for d in p.get("dependencies", [])}
                    dep_graph.setdefault(pname, set()).update(deps)
                for r7_crate in sorted(R7_ENGINE_CRATES):
                    if r7_crate not in dep_graph:
                        continue
                    visited: set[str] = set()
                    queue = list(dep_graph[r7_crate])
                    while queue:
                        curr = queue.pop(0)
                        if curr == "simivo-core":
                            findings.append(Finding(
                                rule="r7_crate_depends_on_simivo_core",
                                severity="error",
                                path=str(eff_lock),
                                line=None,
                                message=f"Cargo.lock shows R7 crate '{r7_crate}' depends (directly or transitively) on simivo-core",
                                detail={"crate": r7_crate},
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

    # 3. Check R7 crate Cargo.toml manifests directly when engine_root or .engine-r7 is present.
    manifest_roots: list[Path] = []
    if engine_root is not None and engine_root.is_dir():
        manifest_roots.append(engine_root)
    if game_root is not None and (game_root / ".engine-r7").exists():
        manifest_roots.append((game_root / ".engine-r7").resolve())
    r7_manifests = _check_r7_crate_manifests(manifest_roots, findings)

    return {
        "ok": len(findings) == 0,
        "core_instances": list(core_instances.values()),
        "lock_core_count": lock_core_count,
        "r7_core_leaks": r7_core_leaks,
        "r7_manifests": r7_manifests,
        "findings": [f.to_dict() for f in findings],
    }


def check_provenance(
    *,
    engine_root: Path | None = None,
    game_root: Path | None = None,
    expected_engine_sha: str | None = None,
    expected_engine_path: Path | None = None,
    expected_r5_sha: str | None = None,
    expected_r7_sha: str | None = None,
    expected_r7_path: Path | None = None,
    require_r7_pin: bool = False,
    cargo_tree_path: Path | None = None,
    forbidden_deps: Sequence[str] = (),
    allowed_external_deps: Sequence[str] | None = None,
    allow_git_deps: Sequence[str] = (),
) -> dict[str, Any]:
    """Verify .engine / .engine-r7 symlinks, sha256 pin files, Cargo.lock integrity, and cargo tree provenance."""
    findings: list[Finding] = []
    info: dict[str, Any] = {
        "engine_head": None,
        "engine_symlink": None,
        "engine_r7_symlink": None,
        "pin_files": {},
        "lockfiles": {},
        "cargo_tree": None,
    }
    allowed_roots: list[Path] = []
    allowed_git_set = set(allow_git_deps)
    forbidden_set = set(forbidden_deps)
    allowed_ext_set = set(allowed_external_deps) if allowed_external_deps is not None else None

    eff_engine_root_sha = expected_r7_sha if expected_r7_sha is not None else expected_engine_sha
    eff_r5_link_sha = expected_r5_sha if expected_r5_sha is not None else expected_engine_sha

    if engine_root is not None:
        eroot = engine_root.resolve()
        allowed_roots.append(eroot)
        head = _git_head(eroot)
        info["engine_head"] = head
        if eff_engine_root_sha:
            if head is None:
                findings.append(Finding(
                    rule="provenance_missing_git_head",
                    severity="error",
                    path=str(eroot),
                    line=None,
                    message=f"Unable to read git HEAD for engine root: {eroot}",
                    detail={"expected_sha": eff_engine_root_sha},
                ))
            elif not _sha_matches(head, eff_engine_root_sha):
                findings.append(Finding(
                    rule="provenance_engine_sha_mismatch",
                    severity="error",
                    path=str(eroot),
                    line=None,
                    message=f"Engine HEAD {head} does not match expected {eff_engine_root_sha}",
                    detail={"actual_sha": head, "expected_sha": eff_engine_root_sha},
                ))

    if game_root is not None:
        groot = game_root.resolve()
        allowed_roots.append(groot)
        # Check .engine (R5 pinned core).
        link_path = groot / ".engine"
        if not link_path.exists() and not link_path.is_symlink():
            findings.append(Finding(
                rule="provenance_missing_engine_link",
                severity="error",
                path=str(link_path),
                line=None,
                message=f"Missing .engine symlink/directory in game root: {link_path}",
                detail={},
            ))
        elif link_path.is_symlink() and not link_path.exists():
            findings.append(Finding(
                rule="provenance_broken_engine_link",
                severity="error",
                path=str(link_path),
                line=None,
                message=f"Broken .engine symlink -> {os.readlink(link_path)}",
                detail={"raw_target": os.readlink(link_path)},
            ))
        else:
            resolved_engine = link_path.resolve(strict=True)
            allowed_roots.append(resolved_engine)
            link_head = _git_head(resolved_engine)
            info["engine_symlink"] = {
                "path": str(link_path),
                "is_symlink": link_path.is_symlink(),
                "raw_target": os.readlink(link_path) if link_path.is_symlink() else None,
                "resolved_target": str(resolved_engine),
                "git_head": link_head,
            }
            if expected_engine_path is not None and resolved_engine != expected_engine_path.resolve():
                findings.append(Finding(
                    rule="provenance_engine_path_mismatch",
                    severity="error",
                    path=str(link_path),
                    line=None,
                    message=(
                        f".engine resolves to {resolved_engine}, "
                        f"expected {expected_engine_path.resolve()}"
                    ),
                    detail={
                        "actual_target": str(resolved_engine),
                        "expected_target": str(expected_engine_path.resolve()),
                    },
                ))
            if eff_r5_link_sha:
                if link_head is None:
                    findings.append(Finding(
                        rule="provenance_missing_link_git_head",
                        severity="error",
                        path=str(resolved_engine),
                        line=None,
                        message=f"Unable to read git HEAD for .engine target {resolved_engine}",
                        detail={"expected_sha": eff_r5_link_sha},
                    ))
                elif not _sha_matches(link_head, eff_r5_link_sha):
                    findings.append(Finding(
                        rule="provenance_engine_sha_mismatch",
                        severity="error",
                        path=str(link_path),
                        line=None,
                        message=f".engine target HEAD {link_head} does not match expected {eff_r5_link_sha}",
                        detail={"actual_sha": link_head, "expected_sha": eff_r5_link_sha},
                    ))
            engine_pin = groot / "tools" / "engine.sha256"
            if engine_pin.is_file():
                info["pin_files"]["engine.sha256"] = _verify_sha256_pin_file(
                    engine_pin, resolved_engine, "tools/engine.sha256", findings
                )

        # Check .engine-r7 (R7 modules checkout) and tools/r7-modules.sha256.
        r7_link = groot / ".engine-r7"
        r7_pin = groot / "tools" / "r7-modules.sha256"
        check_r7 = require_r7_pin or r7_link.exists() or r7_link.is_symlink() or r7_pin.is_file() or expected_r7_sha is not None or expected_r7_path is not None
        if check_r7:
            if not r7_link.exists() and not r7_link.is_symlink():
                findings.append(Finding(
                    rule="provenance_missing_r7_link",
                    severity="error",
                    path=str(r7_link),
                    line=None,
                    message=f"Missing .engine-r7 symlink/directory in game root: {r7_link}",
                    detail={},
                ))
            elif r7_link.is_symlink() and not r7_link.exists():
                findings.append(Finding(
                    rule="provenance_broken_r7_link",
                    severity="error",
                    path=str(r7_link),
                    line=None,
                    message=f"Broken .engine-r7 symlink -> {os.readlink(r7_link)}",
                    detail={"raw_target": os.readlink(r7_link)},
                ))
            else:
                resolved_r7 = r7_link.resolve(strict=True)
                allowed_roots.append(resolved_r7)
                r7_head = _git_head(resolved_r7)
                info["engine_r7_symlink"] = {
                    "path": str(r7_link),
                    "is_symlink": r7_link.is_symlink(),
                    "raw_target": os.readlink(r7_link) if r7_link.is_symlink() else None,
                    "resolved_target": str(resolved_r7),
                    "git_head": r7_head,
                }
                if expected_r7_path is not None and resolved_r7 != expected_r7_path.resolve():
                    findings.append(Finding(
                        rule="provenance_r7_path_mismatch",
                        severity="error",
                        path=str(r7_link),
                        line=None,
                        message=(
                            f".engine-r7 resolves to {resolved_r7}, "
                            f"expected {expected_r7_path.resolve()}"
                        ),
                        detail={
                            "actual_target": str(resolved_r7),
                            "expected_target": str(expected_r7_path.resolve()),
                        },
                    ))
                if expected_r7_sha:
                    if r7_head is None:
                        findings.append(Finding(
                            rule="provenance_missing_r7_git_head",
                            severity="error",
                            path=str(resolved_r7),
                            line=None,
                            message=f"Unable to read git HEAD for .engine-r7 target {resolved_r7}",
                            detail={"expected_sha": expected_r7_sha},
                        ))
                    elif not _sha_matches(r7_head, expected_r7_sha):
                        findings.append(Finding(
                            rule="provenance_r7_sha_mismatch",
                            severity="error",
                            path=str(r7_link),
                            line=None,
                            message=f".engine-r7 target HEAD {r7_head} does not match expected {expected_r7_sha}",
                            detail={"actual_sha": r7_head, "expected_sha": expected_r7_sha},
                        ))
                if r7_pin.is_file():
                    info["pin_files"]["r7-modules.sha256"] = _verify_sha256_pin_file(
                        r7_pin, resolved_r7, "tools/r7-modules.sha256", findings
                    )
                elif require_r7_pin:
                    findings.append(Finding(
                        rule="provenance_missing_r7_pin",
                        severity="error",
                        path=str(r7_pin),
                        line=None,
                        message=f"Missing required R7 modules pin file: {r7_pin}",
                        detail={},
                    ))

    # Inspect Cargo.lock files.
    lock_targets: list[tuple[str, Path]] = []
    if engine_root is not None and (engine_root / "Cargo.lock").is_file():
        lock_targets.append(("engine", engine_root / "Cargo.lock"))
    if game_root is not None and (game_root / "Cargo.lock").is_file():
        lock_targets.append(("game", game_root / "Cargo.lock"))

    for role, lock_path in lock_targets:
        raw = _read_text_if_not_binary(lock_path)
        if raw is None:
            findings.append(Finding(
                rule="provenance_lockfile_unreadable",
                severity="error",
                path=str(lock_path),
                line=None,
                message=f"Unable to read {lock_path}",
                detail={"role": role},
            ))
            continue
        try:
            lock_data = tomllib.loads(raw)
        except tomllib.TOMLDecodeError as exc:
            findings.append(Finding(
                rule="provenance_lockfile_invalid",
                severity="error",
                path=str(lock_path),
                line=None,
                message=f"Invalid TOML in {lock_path}: {exc}",
                detail={"role": role},
            ))
            continue

        pkgs = lock_data.get("package", [])
        local_pkgs: list[str] = []
        registry_pkgs: list[str] = []
        git_pkgs: list[str] = []

        for pkg in pkgs:
            name = str(pkg.get("name", ""))
            source = str(pkg.get("source", ""))
            if not source:
                local_pkgs.append(name)
            elif source.startswith("git+"):
                git_pkgs.append(name)
                if name not in allowed_git_set:
                    findings.append(Finding(
                        rule="provenance_unexpected_git_dep",
                        severity="error",
                        path=str(lock_path),
                        line=None,
                        message=f"Unexpected git dependency in {role} Cargo.lock: {name} ({source})",
                        detail={"role": role, "package": name, "source": source},
                    ))
            else:
                registry_pkgs.append(name)
                if allowed_ext_set is not None and name not in allowed_ext_set:
                    findings.append(Finding(
                        rule="provenance_unexpected_external_dep",
                        severity="error",
                        path=str(lock_path),
                        line=None,
                        message=f"External dependency '{name}' not in allowlist ({role} Cargo.lock)",
                        detail={"role": role, "package": name, "source": source},
                    ))

            if _match_rw(name) or _match_rw(source):
                findings.append(Finding(
                    rule="provenance_rw_dep",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Rusted Warfare package/source in {role} Cargo.lock: {name}",
                    detail={"role": role, "package": name, "source": source},
                ))
            if role == "engine" and re.match(r"^ember[-_]", name, re.IGNORECASE):
                findings.append(Finding(
                    rule="provenance_game_dep_in_engine",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Game crate '{name}' leaked into engine Cargo.lock",
                    detail={"role": role, "package": name},
                ))
            if name in forbidden_set:
                findings.append(Finding(
                    rule="provenance_forbidden_dep",
                    severity="error",
                    path=str(lock_path),
                    line=None,
                    message=f"Forbidden dependency '{name}' found in {role} Cargo.lock",
                    detail={"role": role, "package": name},
                ))

        info["lockfiles"][role] = {
            "path": str(lock_path),
            "total_packages": len(pkgs),
            "local_count": len(local_pkgs),
            "registry_count": len(registry_pkgs),
            "git_count": len(git_pkgs),
        }

    # Inspect optional cargo tree output.
    if cargo_tree_path is not None:
        tree_raw = _read_text_if_not_binary(cargo_tree_path)
        if tree_raw is None:
            findings.append(Finding(
                rule="provenance_cargo_tree_unreadable",
                severity="error",
                path=str(cargo_tree_path),
                line=None,
                message=f"Unable to read cargo tree file: {cargo_tree_path}",
                detail={},
            ))
        else:
            entries = parse_cargo_tree_text(tree_raw)
            info["cargo_tree"] = {
                "path": str(cargo_tree_path),
                "entries": len(entries),
                "unique_packages": sorted({e["name"] for e in entries}),
            }
            for e in entries:
                name = e["name"]
                if _match_rw(name) or _match_rw(e["raw"]):
                    findings.append(Finding(
                        rule="provenance_rw_cargo_tree",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=e["line"],
                        message=f"Rusted Warfare entry in cargo tree: {e['raw']}",
                        detail=e,
                    ))
                if e["git_url"] and name not in allowed_git_set:
                    findings.append(Finding(
                        rule="provenance_unexpected_git_dep",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=e["line"],
                        message=f"Unexpected git dependency in cargo tree: {name} ({e['git_url']})",
                        detail=e,
                    ))
                if name in forbidden_set:
                    findings.append(Finding(
                        rule="provenance_forbidden_dep",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=e["line"],
                        message=f"Forbidden dependency '{name}' in cargo tree",
                        detail=e,
                    ))
                if e["local_path"] and allowed_roots:
                    lp = Path(e["local_path"]).resolve()
                    if not any(lp == r or lp.is_relative_to(r) for r in allowed_roots):
                        findings.append(Finding(
                            rule="provenance_external_path_dep",
                            severity="error",
                            path=str(cargo_tree_path),
                            line=e["line"],
                            message=f"Local path dependency '{name}' points outside approved roots: {lp}",
                            detail={**e, "resolved_path": str(lp), "allowed_roots": [str(r) for r in allowed_roots]},
                        ))
                if (
                    allowed_ext_set is not None
                    and not e["local_path"]
                    and not e["git_url"]
                    and name not in allowed_ext_set
                ):
                    findings.append(Finding(
                        rule="provenance_unexpected_external_dep",
                        severity="error",
                        path=str(cargo_tree_path),
                        line=e["line"],
                        message=f"External crate '{name}' in cargo tree not in allowlist",
                        detail=e,
                    ))

    return {
        "ok": len(findings) == 0,
        "info": info,
        "findings": [f.to_dict() for f in findings],
    }


def run_audit(
    *,
    engine_root: Path | None = None,
    game_root: Path | None = None,
    rw_allowlist: Sequence[str] = DEFAULT_RW_ALLOWLIST,
    generic_crates: Sequence[str] | None = None,
    dual_consumers: Sequence[tuple[str, Sequence[Path]]] = (),
    check_anti_fallback_flag: bool = False,
    match_src_dir: Path | None = None,
    expected_engine_sha: str | None = None,
    expected_engine_path: Path | None = None,
    expected_r5_sha: str | None = None,
    expected_r7_sha: str | None = None,
    expected_r7_path: Path | None = None,
    require_r7_pin: bool = False,
    verify_single_core_flag: bool = False,
    expected_core_path: Path | None = None,
    cargo_tree_path: Path | None = None,
    forbidden_deps: Sequence[str] = (),
    allowed_external_deps: Sequence[str] | None = None,
    allow_git_deps: Sequence[str] = (),
) -> dict[str, Any]:
    """Run all configured R7 independence, boundary, dual-consumer, anti-fallback, single-core, and provenance checks."""
    checks: dict[str, Any] = {}
    all_findings: list[dict[str, Any]] = []

    if engine_root is not None:
        rw_res = check_rw_independence(engine_root, allowlist=rw_allowlist, cargo_tree_path=cargo_tree_path)
        checks["rw_independence"] = rw_res
        all_findings.extend(rw_res["findings"])

        leak_res = check_game_rule_leak(engine_root, generic_crates=generic_crates)
        checks["game_rule_leak"] = leak_res
        all_findings.extend(leak_res["findings"])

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

    effective_match_src = match_src_dir
    if effective_match_src is None and check_anti_fallback_flag and game_root is not None:
        effective_match_src = game_root / "crates" / "match" / "src"
    if effective_match_src is not None:
        af_res = check_anti_fallback(effective_match_src)
        checks["anti_fallback"] = af_res
        all_findings.extend(af_res["findings"])

    if verify_single_core_flag:
        sc_res = verify_single_core(
            cargo_tree_path=cargo_tree_path,
            engine_root=engine_root,
            game_root=game_root,
            expected_core_path=expected_core_path,
        )
        checks["single_core"] = sc_res
        all_findings.extend(sc_res["findings"])
    elif engine_root is not None:
        # Even without --verify-single-core, enforce R7 crate Cargo.toml zero-simivo-core and dep boundaries if present.
        r7_manifest_findings: list[Finding] = []
        r7_manifests = _check_r7_crate_manifests([engine_root], r7_manifest_findings)
        if r7_manifests or r7_manifest_findings:
            checks["r7_crate_boundaries"] = {
                "ok": len(r7_manifest_findings) == 0,
                "r7_manifests": r7_manifests,
                "findings": [f.to_dict() for f in r7_manifest_findings],
            }
            all_findings.extend(f.to_dict() for f in r7_manifest_findings)

    if (
        engine_root is not None
        or game_root is not None
        or cargo_tree_path is not None
        or expected_engine_sha is not None
        or expected_r5_sha is not None
        or expected_r7_sha is not None
    ):
        prov_res = check_provenance(
            engine_root=engine_root,
            game_root=game_root,
            expected_engine_sha=expected_engine_sha,
            expected_engine_path=expected_engine_path,
            expected_r5_sha=expected_r5_sha,
            expected_r7_sha=expected_r7_sha,
            expected_r7_path=expected_r7_path,
            require_r7_pin=require_r7_pin,
            cargo_tree_path=cargo_tree_path,
            forbidden_deps=forbidden_deps,
            allowed_external_deps=allowed_external_deps,
            allow_git_deps=allow_git_deps,
        )
        checks["provenance"] = prov_res
        all_findings.extend(prov_res["findings"])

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
        description="Audit Simivo R7 independence, generic crate boundaries, dual consumers, anti-fallback, and provenance."
    )
    parser.add_argument("--engine-root", type=Path, help="Path to Simivo engine repository/worktree root")
    parser.add_argument("--game-root", type=Path, help="Path to consumer game repository/worktree root (e.g. simivo-rts)")
    parser.add_argument(
        "--rw-allowlist",
        action="append",
        default=None,
        help="Glob pattern (relative to engine root) allowed to mention Rusted Warfare in docs; never applies to crates/, src/, Cargo.toml, Cargo.lock",
    )
    parser.add_argument(
        "--generic-crates",
        nargs="+",
        default=None,
        help="Optional explicit list/glob of generic engine crate names to audit for game-rule leakage",
    )
    parser.add_argument(
        "--dual-consumer",
        action="append",
        type=_parse_dual_consumer_spec,
        default=[],
        help="Verify dual consumption: '<crate>:<consumer_path_1>:<consumer_path_2>' (repeatable)",
    )
    parser.add_argument(
        "--check-anti-fallback",
        action="store_true",
        help="Run anti-fallback BFS audit on <game-root>/crates/match/src (or --match-src-dir)",
    )
    parser.add_argument(
        "--match-src-dir",
        type=Path,
        default=None,
        help="Explicit path to match crate src/ directory for anti-fallback audit",
    )
    parser.add_argument("--expected-engine-sha", type=str, default=None, help="Expected git HEAD SHA of engine / .engine target")
    parser.add_argument("--expected-engine-path", type=Path, default=None, help="Expected resolved target path of game .engine symlink")
    parser.add_argument("--expected-r5-sha", type=str, default=None, help="Expected git HEAD SHA of game .engine (R5 940c095) target")
    parser.add_argument("--expected-r7-sha", type=str, default=None, help="Expected git HEAD SHA of R7 engine root and game .engine-r7 target")
    parser.add_argument("--expected-r7-path", type=Path, default=None, help="Expected resolved target path of game .engine-r7 symlink")
    parser.add_argument("--require-r7-pin", action="store_true", help="Require .engine-r7 symlink and tools/r7-modules.sha256 pin file in game root")
    parser.add_argument(
        "--verify-single-core",
        action="store_true",
        help="Verify exactly one simivo-core resolves (from .engine/crates/core) and R7 crates have zero simivo-core dependency",
    )
    parser.add_argument("--expected-core-path", type=Path, default=None, help="Expected resolved path of the single simivo-core crate")
    parser.add_argument("--cargo-tree", type=Path, default=None, help="Optional captured `cargo tree` text file to audit")
    parser.add_argument("--forbidden-dep", action="append", default=[], help="Dependency name forbidden in Cargo.lock / cargo tree (repeatable)")
    parser.add_argument(
        "--allowed-external-deps",
        nargs="+",
        default=None,
        help="If provided, flag any external registry dependency outside this set",
    )
    parser.add_argument("--allow-git-dep", action="append", default=[], help="Explicitly allowed git dependency name (repeatable)")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional path to write JSON report")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if not any([
        args.engine_root,
        args.game_root,
        args.dual_consumer,
        args.match_src_dir,
        args.cargo_tree,
    ]):
        parser.error("Provide at least one audit target (--engine-root, --game-root, --dual-consumer, --match-src-dir, or --cargo-tree)")

    allowlist = tuple(args.rw_allowlist) if args.rw_allowlist is not None else DEFAULT_RW_ALLOWLIST
    report = run_audit(
        engine_root=args.engine_root,
        game_root=args.game_root,
        rw_allowlist=allowlist,
        generic_crates=args.generic_crates,
        dual_consumers=args.dual_consumer,
        check_anti_fallback_flag=args.check_anti_fallback,
        match_src_dir=args.match_src_dir,
        expected_engine_sha=args.expected_engine_sha,
        expected_engine_path=args.expected_engine_path,
        expected_r5_sha=args.expected_r5_sha,
        expected_r7_sha=args.expected_r7_sha,
        expected_r7_path=args.expected_r7_path,
        require_r7_pin=args.require_r7_pin,
        verify_single_core_flag=args.verify_single_core,
        expected_core_path=args.expected_core_path,
        cargo_tree_path=args.cargo_tree,
        forbidden_deps=args.forbidden_dep,
        allowed_external_deps=args.allowed_external_deps,
        allow_git_deps=args.allow_git_dep,
    )
    rendered = json.dumps(report, indent=2, sort_keys=False) + "\n"
    if args.json_out is not None:
        args.json_out.write_text(rendered, encoding="utf-8")
    sys.stdout.write(rendered)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
