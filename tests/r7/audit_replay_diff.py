#!/usr/bin/env python3
"""Simivo R7 cross-process replay diff, archive anti-tamper, receipt, and evidence manifest auditor.

Pure Python 3 standard library (3.11+). Supports:
  - Cross-process CSV (simivo-scenes) and JSONL (ember-host tape.jsonl / generic) trace comparison
    with exact first-divergence localization, strict empty-trace and length-mismatch failure.
  - SIMIVO-REPLAY/1 and SIMIVO-REPLAY/2+ envelope integrity, rule-version binding, frame digest
    verification, middle-frame tamper detection, relabel detection, and truncation checks.
  - JSONL tape checksum/version/summary/rule-manifest validation and receipt log auditing for
    stale generation commands, stale/dead entity IDs, and reused allocated IDs.
  - Immutable R5/R6 archived baseline evidence SHA-256 manifest verification.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import gzip
import hashlib
import io
import json
from pathlib import Path
import re
import sys
from typing import Any, Mapping, Sequence

SCHEMA_VERSION = "r7-replay-audit/1"

FNV_OFFSET = 0xCBF29CE484222325
FNV_PRIME = 0x100000001B3
FNV_MASK = 0xFFFFFFFFFFFFFFFF

SIMIVO_MAX_BYTES = 32 * 1024 * 1024
SIMIVO_MAX_STEPS = 100_000
SIMIVO_MAX_EVENTS = 4096
SIMIVO_MAGIC_RE = re.compile(r"^SIMIVO-REPLAY/([1-9][0-9]*)$")
HEX16_RE = re.compile(r"^[0-9a-f]{16}$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

DEFAULT_ALLOWED_SIMIVO_RULES: dict[int, frozenset[str] | None] = {
    1: None,
    2: frozenset({"simivo-r5-regroup"}),
}

EMBER_R6_FORMAT = "ember-basin"
EMBER_R7_FORMAT = "ember-basin-r7"
EMBER_R7_RULES = "ember-basin-r7-v1"
EMBER_VISIBLE_VIEW_VERSION = 1

SIMIVO_ARCHIVE_KEYS: frozenset[str] = frozenset({"rules", "start", "step_ms", "steps", "events", "frames"})
SIMIVO_FRAME_KEYS: frozenset[str] = frozenset({"step", "inputs", "expected"})

COMMAND_ID_SCALAR_KEYS: frozenset[str] = frozenset({
    "worker",
    "building",
    "target",
    "mine",
    "job",
    "actor",
    "entity",
    "unit",
    "id",
    "handle",
    "source",
})
COMMAND_ID_LIST_KEYS: frozenset[str] = frozenset({
    "units",
    "actors",
    "entities",
    "targets",
    "ids",
    "handles",
})


@dataclass
class Violation:
    rule: str
    severity: str
    message: str
    detail: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def fnv1a64(data: bytes, state: int = FNV_OFFSET) -> int:
    """Compute FNV-1a 64-bit hash matching crates/scenes/src/replay.rs and ember-host/src/record.rs."""
    value = state
    for b in data:
        value = ((value ^ b) * FNV_PRIME) & FNV_MASK
    return value


def simivo_frame_digest(magic: str, rules: str | None, csv_line: bytes) -> int:
    """Compute SIMIVO-REPLAY per-frame digest (V1 commits line; V2+ commits magic + rules + line)."""
    if rules is None:
        return fnv1a64(csv_line)
    prefix = f"{magic}\n{rules}\n".encode("utf-8")
    return fnv1a64(prefix + csv_line)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _unique_json_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    obj: dict[str, Any] = {}
    for k, v in pairs:
        if k in obj:
            raise ValueError(f"duplicate JSON key: {k!r}")
        obj[k] = v
    return obj


def _loads_strict(raw: bytes | str) -> Any:
    if isinstance(raw, bytes):
        raw = raw.decode("utf-8")
    return json.loads(raw, object_pairs_hook=_unique_json_pairs)


def _open_maybe_gzip_bytes(path: Path) -> bytes:
    if path.suffix == ".gz":
        with gzip.open(path, "rb") as f:
            return f.read()
    return path.read_bytes()


def _detect_trace_format(path: Path, raw: bytes) -> str:
    name = path.name.lower()
    if name.endswith(".csv"):
        return "csv"
    if name.endswith((".jsonl", ".ndjson", ".jsonl.gz", ".ndjson.gz")):
        return "jsonl"
    first_nonempty = next((ln.strip() for ln in raw.splitlines() if ln.strip()), b"")
    if first_nonempty.startswith((b"{", b"[")):
        return "jsonl"
    return "csv"


def _first_json_diff(a: Any, b: Any, path: str = "") -> tuple[str, Any, Any] | None:
    """Recursively locate the exact first differing JSON field path."""
    if type(a) is not type(b):
        return (path or "$", a, b)
    if isinstance(a, dict):
        keys_a = list(a.keys())
        keys_b = list(b.keys())
        # Check alignment keys first if present at root level.
        priority = [k for k in ("step", "tick", "generation") if (k in a or k in b)] if not path else []
        ordered = []
        seen = set()
        for k in [*priority, *keys_a, *keys_b]:
            if k not in seen:
                seen.add(k)
                ordered.append(k)
        for k in ordered:
            sub = f"{path}.{k}" if path else k
            if k not in a:
                return (sub, "<missing>", b[k])
            if k not in b:
                return (sub, a[k], "<missing>")
            diff = _first_json_diff(a[k], b[k], sub)
            if diff is not None:
                return diff
        return None
    if isinstance(a, list):
        common = min(len(a), len(b))
        for idx in range(common):
            sub = f"{path}[{idx}]"
            diff = _first_json_diff(a[idx], b[idx], sub)
            if diff is not None:
                return diff
        if len(a) != len(b):
            return (f"{path}.length" if path else "length", len(a), len(b))
        return None
    if a != b:
        return (path or "$", a, b)
    return None


def _coerce_int_or_none(val: Any) -> int | None:
    if type(val) is int:
        return val
    if isinstance(val, str):
        s = val.strip()
        if s and (s.isdigit() or (s.startswith("-") and s[1:].isdigit())):
            return int(s)
    return None


def _extract_coords(row: Mapping[str, Any]) -> tuple[int | None, int | None, int | None]:
    return (
        _coerce_int_or_none(row.get("step")),
        _coerce_int_or_none(row.get("tick")),
        _coerce_int_or_none(row.get("generation")),
    )


def _parse_csv_trace(raw: bytes, label: str) -> tuple[list[str], list[tuple[int, str, dict[str, Any]]], list[Violation]]:
    violations: list[Violation] = []
    if not raw.strip():
        violations.append(Violation(
            rule="empty_trace",
            severity="error",
            message=f"CSV trace '{label}' is empty",
            detail={"trace": label},
        ))
        return [], [], violations
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        violations.append(Violation(
            rule="invalid_utf8",
            severity="error",
            message=f"CSV trace '{label}' is not valid UTF-8: {exc}",
            detail={"trace": label},
        ))
        return [], [], violations

    raw_lines = text.splitlines()
    if not raw_lines:
        violations.append(Violation(
            rule="empty_trace",
            severity="error",
            message=f"CSV trace '{label}' has no lines",
            detail={"trace": label},
        ))
        return [], [], violations

    header_reader = next(csv.reader([raw_lines[0]]))
    rows: list[tuple[int, str, dict[str, Any]]] = []
    for lineno, raw_line in enumerate(raw_lines[1:], start=2):
        if not raw_line.strip():
            violations.append(Violation(
                rule="malformed_csv_row",
                severity="error",
                message=f"Blank line in CSV trace '{label}' at line {lineno}",
                detail={"trace": label, "line": lineno},
            ))
            continue
        parsed = next(csv.reader([raw_line]))
        if len(parsed) != len(header_reader):
            violations.append(Violation(
                rule="malformed_csv_row",
                severity="error",
                message=(
                    f"Column count mismatch in CSV trace '{label}' at line {lineno}: "
                    f"expected {len(header_reader)}, got {len(parsed)}"
                ),
                detail={"trace": label, "line": lineno, "expected": len(header_reader), "actual": len(parsed)},
            ))
            continue
        rows.append((lineno, raw_line, dict(zip(header_reader, parsed))))

    if not rows:
        violations.append(Violation(
            rule="empty_trace",
            severity="error",
            message=f"CSV trace '{label}' contains header only and 0 data rows",
            detail={"trace": label, "header": header_reader},
        ))
    return header_reader, rows, violations


def _is_jsonl_header(obj: Any) -> bool:
    return isinstance(obj, dict) and "format" in obj and "tick" not in obj and "step" not in obj


def _is_jsonl_footer(obj: Any) -> bool:
    return isinstance(obj, dict) and "end" in obj and "checksum" in obj and "tick" not in obj and "step" not in obj


def _parse_jsonl_trace(
    raw: bytes,
    label: str,
) -> tuple[
    tuple[int, str, dict[str, Any]] | None,
    list[tuple[int, str, Any]],
    tuple[int, str, dict[str, Any]] | None,
    list[Violation],
]:
    violations: list[Violation] = []
    header: tuple[int, str, dict[str, Any]] | None = None
    footer: tuple[int, str, dict[str, Any]] | None = None
    rows: list[tuple[int, str, Any]] = []

    if not raw.strip():
        violations.append(Violation(
            rule="empty_trace",
            severity="error",
            message=f"JSONL trace '{label}' is empty",
            detail={"trace": label},
        ))
        return None, [], None, violations

    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        violations.append(Violation(
            rule="invalid_utf8",
            severity="error",
            message=f"JSONL trace '{label}' is not valid UTF-8: {exc}",
            detail={"trace": label},
        ))
        return None, [], None, violations

    raw_lines = text.splitlines()
    for lineno, raw_line in enumerate(raw_lines, start=1):
        if not raw_line.strip():
            violations.append(Violation(
                rule="malformed_jsonl_line",
                severity="error",
                message=f"Blank line in JSONL trace '{label}' at line {lineno}",
                detail={"trace": label, "line": lineno},
            ))
            continue
        try:
            obj = _loads_strict(raw_line)
        except (json.JSONDecodeError, ValueError) as exc:
            violations.append(Violation(
                rule="malformed_jsonl_line",
                severity="error",
                message=f"Invalid JSON in '{label}' line {lineno}: {exc}",
                detail={"trace": label, "line": lineno},
            ))
            continue

        if lineno == 1 and _is_jsonl_header(obj):
            header = (lineno, raw_line, obj)
        elif footer is None and _is_jsonl_footer(obj):
            footer = (lineno, raw_line, obj)
        elif footer is not None:
            violations.append(Violation(
                rule="trailing_data",
                severity="error",
                message=f"Unexpected record after footer in '{label}' at line {lineno}",
                detail={"trace": label, "line": lineno},
            ))
        else:
            rows.append((lineno, raw_line, obj))

    if not rows:
        violations.append(Violation(
            rule="empty_trace",
            severity="error",
            message=f"JSONL trace '{label}' contains 0 frame rows",
            detail={"trace": label},
        ))
    return header, rows, footer, violations


def compare_traces(
    path_a: Path,
    path_b: Path,
    *,
    fmt: str = "auto",
    run_meta_a: Path | None = None,
    run_meta_b: Path | None = None,
    allow_same_file: bool = False,
) -> dict[str, Any]:
    """Compare two independent process trace files (CSV or JSONL) and report exact first divergence."""
    violations: list[Violation] = []
    first_divergence: dict[str, Any] | None = None

    if not path_a.is_file():
        violations.append(Violation("missing_trace", "error", f"Trace A not found: {path_a}", {"path": str(path_a)}))
    if not path_b.is_file():
        violations.append(Violation("missing_trace", "error", f"Trace B not found: {path_b}", {"path": str(path_b)}))
    if violations:
        return {
            "ok": False,
            "format": fmt,
            "rows_a": 0,
            "rows_b": 0,
            "common_prefix_len": 0,
            "trailing_extra_a": 0,
            "trailing_extra_b": 0,
            "first_divergence": None,
            "violations": [v.to_dict() for v in violations],
        }

    if not allow_same_file and path_a.resolve() == path_b.resolve():
        violations.append(Violation(
            rule="same_trace_file",
            severity="error",
            message=f"Trace A and Trace B refer to the exact same file: {path_a.resolve()}",
            detail={"path_a": str(path_a), "path_b": str(path_b)},
        ))

    # Optional cross-process PID verification.
    process_info: dict[str, Any] | None = None
    if run_meta_a is not None or run_meta_b is not None:
        if run_meta_a is None or run_meta_b is None:
            violations.append(Violation(
                rule="incomplete_process_metadata",
                severity="error",
                message="Both --run-meta-a and --run-meta-b must be provided together",
                detail={},
            ))
        else:
            try:
                meta_a = _loads_strict(run_meta_a.read_bytes())
                meta_b = _loads_strict(run_meta_b.read_bytes())
                pid_a = meta_a.get("pid")
                pid_b = meta_b.get("pid")
                process_info = {"pid_a": pid_a, "pid_b": pid_b}
                if pid_a is None or pid_b is None:
                    violations.append(Violation(
                        rule="missing_process_pid",
                        severity="error",
                        message="Run metadata missing 'pid' field",
                        detail=process_info,
                    ))
                elif pid_a == pid_b:
                    violations.append(Violation(
                        rule="same_process_pid",
                        severity="error",
                        message=f"Recorder and player share identical PID {pid_a}; expected independent processes",
                        detail=process_info,
                    ))
            except (OSError, ValueError) as exc:
                violations.append(Violation(
                    rule="invalid_process_metadata",
                    severity="error",
                    message=f"Failed reading run metadata: {exc}",
                    detail={},
                ))

    raw_a = _open_maybe_gzip_bytes(path_a)
    raw_b = _open_maybe_gzip_bytes(path_b)
    resolved_fmt = _detect_trace_format(path_a, raw_a) if fmt == "auto" else fmt

    if resolved_fmt == "csv":
        header_a, rows_a, viol_a = _parse_csv_trace(raw_a, str(path_a))
        header_b, rows_b, viol_b = _parse_csv_trace(raw_b, str(path_b))
        violations.extend(viol_a)
        violations.extend(viol_b)

        if header_a != header_b and (header_a or header_b):
            first_divergence = {
                "section": "header",
                "row_index": None,
                "line_a": 1,
                "line_b": 1,
                "step": None,
                "tick": None,
                "generation": None,
                "field": "header",
                "value_a": header_a,
                "value_b": header_b,
                "raw_line_a": ",".join(header_a),
                "raw_line_b": ",".join(header_b),
            }
            violations.append(Violation(
                rule="trace_header_mismatch",
                severity="error",
                message="CSV headers differ between Trace A and Trace B",
                detail=first_divergence,
            ))

        common_count = min(len(rows_a), len(rows_b))
        common_prefix_len = 0
        diverged_rows = 0

        if header_a == header_b and header_a:
            priority_cols = [c for c in ("step", "tick", "generation") if c in header_a]
            other_cols = [c for c in header_a if c not in priority_cols]
            compare_cols = priority_cols + other_cols

            for idx in range(common_count):
                line_a, raw_line_a, rec_a = rows_a[idx]
                line_b, raw_line_b, rec_b = rows_b[idx]
                row_diff: tuple[str, Any, Any] | None = None
                for col in compare_cols:
                    if rec_a[col] != rec_b[col]:
                        row_diff = (col, rec_a[col], rec_b[col])
                        break
                if row_diff is None:
                    if first_divergence is None:
                        common_prefix_len += 1
                else:
                    diverged_rows += 1
                    if first_divergence is None:
                        step, tick, gen = _extract_coords(rec_a)
                        first_divergence = {
                            "section": "row",
                            "row_index": idx,
                            "line_a": line_a,
                            "line_b": line_b,
                            "step": step,
                            "tick": tick,
                            "generation": gen,
                            "field": row_diff[0],
                            "value_a": row_diff[1],
                            "value_b": row_diff[2],
                            "raw_line_a": raw_line_a,
                            "raw_line_b": raw_line_b,
                        }
                        violations.append(Violation(
                            rule="trace_divergence",
                            severity="error",
                            message=(
                                f"First divergence at row {idx} (step={step}, tick={tick}, gen={gen}), "
                                f"field '{row_diff[0]}': {row_diff[1]!r} != {row_diff[2]!r}"
                            ),
                            detail=first_divergence,
                        ))

        trailing_a = max(0, len(rows_a) - len(rows_b))
        trailing_b = max(0, len(rows_b) - len(rows_a))
        if len(rows_a) != len(rows_b):
            violations.append(Violation(
                rule="length_mismatch",
                severity="error",
                message=(
                    f"Trace row count mismatch: A has {len(rows_a)} rows, B has {len(rows_b)} rows "
                    f"(common_prefix_len={common_prefix_len}, trailing_extra_a={trailing_a}, trailing_extra_b={trailing_b})"
                ),
                detail={
                    "rows_a": len(rows_a),
                    "rows_b": len(rows_b),
                    "common_prefix_len": common_prefix_len,
                    "trailing_extra_a": trailing_a,
                    "trailing_extra_b": trailing_b,
                },
            ))

        return {
            "ok": len(violations) == 0,
            "format": "csv",
            "rows_a": len(rows_a),
            "rows_b": len(rows_b),
            "common_prefix_len": common_prefix_len,
            "trailing_extra_a": trailing_a,
            "trailing_extra_b": trailing_b,
            "diverged_rows": diverged_rows,
            "first_divergence": first_divergence,
            "process_info": process_info,
            "violations": [v.to_dict() for v in violations],
        }

    # JSONL comparison.
    hdr_a, rows_a, ftr_a, viol_a = _parse_jsonl_trace(raw_a, str(path_a))
    hdr_b, rows_b, ftr_b, viol_b = _parse_jsonl_trace(raw_b, str(path_b))
    violations.extend(viol_a)
    violations.extend(viol_b)

    if (hdr_a is None) != (hdr_b is None):
        first_divergence = {
            "section": "header",
            "row_index": None,
            "line_a": hdr_a[0] if hdr_a else None,
            "line_b": hdr_b[0] if hdr_b else None,
            "step": None,
            "tick": None,
            "generation": None,
            "field": "header",
            "value_a": hdr_a[2] if hdr_a else None,
            "value_b": hdr_b[2] if hdr_b else None,
            "raw_line_a": hdr_a[1] if hdr_a else "",
            "raw_line_b": hdr_b[1] if hdr_b else "",
        }
        violations.append(Violation(
            rule="trace_header_mismatch",
            severity="error",
            message="One JSONL trace has a header object while the other does not",
            detail=first_divergence,
        ))
    elif hdr_a is not None and hdr_b is not None:
        hdiff = _first_json_diff(hdr_a[2], hdr_b[2], "header")
        if hdiff is not None:
            first_divergence = {
                "section": "header",
                "row_index": None,
                "line_a": hdr_a[0],
                "line_b": hdr_b[0],
                "step": None,
                "tick": None,
                "generation": _coerce_int_or_none(hdr_a[2].get("generation")),
                "field": hdiff[0],
                "value_a": hdiff[1],
                "value_b": hdiff[2],
                "raw_line_a": hdr_a[1],
                "raw_line_b": hdr_b[1],
            }
            fmt_pair = {hdr_a[2].get("format"), hdr_b[2].get("format")}
            if fmt_pair == {EMBER_R6_FORMAT, EMBER_R7_FORMAT}:
                violations.append(Violation(
                    rule="r6_r7_format_mixing_or_relabel",
                    severity="error",
                    message=(
                        f"Mixed R6 ({EMBER_R6_FORMAT!r}) and R7 ({EMBER_R7_FORMAT!r}) "
                        "game replay formats across compared traces"
                    ),
                    detail=first_divergence,
                ))
            else:
                violations.append(Violation(
                    rule="trace_header_mismatch",
                    severity="error",
                    message=f"JSONL header differs at '{hdiff[0]}': {hdiff[1]!r} != {hdiff[2]!r}",
                    detail=first_divergence,
                ))

    common_count = min(len(rows_a), len(rows_b))
    common_prefix_len = 0
    diverged_rows = 0
    row_first_diff: dict[str, Any] | None = None

    for idx in range(common_count):
        line_a, raw_line_a, rec_a = rows_a[idx]
        line_b, raw_line_b, rec_b = rows_b[idx]
        diff = _first_json_diff(rec_a, rec_b)
        if diff is None:
            if row_first_diff is None:
                common_prefix_len += 1
        else:
            diverged_rows += 1
            if row_first_diff is None:
                step, tick, gen = _extract_coords(rec_a) if isinstance(rec_a, dict) else (None, None, None)
                row_first_diff = {
                    "section": "row",
                    "row_index": idx,
                    "line_a": line_a,
                    "line_b": line_b,
                    "step": step,
                    "tick": tick,
                    "generation": gen,
                    "field": diff[0],
                    "value_a": diff[1],
                    "value_b": diff[2],
                    "raw_line_a": raw_line_a,
                    "raw_line_b": raw_line_b,
                }
                if first_divergence is None:
                    first_divergence = row_first_diff
                violations.append(Violation(
                    rule="trace_divergence",
                    severity="error",
                    message=(
                        f"First divergence at row {idx} (step={step}, tick={tick}, gen={gen}), "
                        f"field '{diff[0]}': {diff[1]!r} != {diff[2]!r}"
                    ),
                    detail=row_first_diff,
                ))

    if (ftr_a is None) != (ftr_b is None):
        fdiv = {
            "section": "footer",
            "row_index": None,
            "line_a": ftr_a[0] if ftr_a else None,
            "line_b": ftr_b[0] if ftr_b else None,
            "step": None,
            "tick": None,
            "generation": None,
            "field": "footer",
            "value_a": ftr_a[2] if ftr_a else None,
            "value_b": ftr_b[2] if ftr_b else None,
            "raw_line_a": ftr_a[1] if ftr_a else "",
            "raw_line_b": ftr_b[1] if ftr_b else "",
        }
        if first_divergence is None:
            first_divergence = fdiv
        violations.append(Violation(
            rule="trace_footer_mismatch",
            severity="error",
            message="One JSONL trace has a footer checksum record while the other does not",
            detail=fdiv,
        ))
    elif ftr_a is not None and ftr_b is not None:
        fdiff = _first_json_diff(ftr_a[2], ftr_b[2], "footer")
        if fdiff is not None:
            fdiv = {
                "section": "footer",
                "row_index": None,
                "line_a": ftr_a[0],
                "line_b": ftr_b[0],
                "step": None,
                "tick": None,
                "generation": None,
                "field": fdiff[0],
                "value_a": fdiff[1],
                "value_b": fdiff[2],
                "raw_line_a": ftr_a[1],
                "raw_line_b": ftr_b[1],
            }
            if first_divergence is None:
                first_divergence = fdiv
            violations.append(Violation(
                rule="trace_footer_mismatch",
                severity="error",
                message=f"JSONL footer differs at '{fdiff[0]}': {fdiff[1]!r} != {fdiff[2]!r}",
                detail=fdiv,
            ))

    trailing_a = max(0, len(rows_a) - len(rows_b))
    trailing_b = max(0, len(rows_b) - len(rows_a))
    if len(rows_a) != len(rows_b):
        violations.append(Violation(
            rule="length_mismatch",
            severity="error",
            message=(
                f"Trace row count mismatch: A has {len(rows_a)} rows, B has {len(rows_b)} rows "
                f"(common_prefix_len={common_prefix_len}, trailing_extra_a={trailing_a}, trailing_extra_b={trailing_b})"
            ),
            detail={
                "rows_a": len(rows_a),
                "rows_b": len(rows_b),
                "common_prefix_len": common_prefix_len,
                "trailing_extra_a": trailing_a,
                "trailing_extra_b": trailing_b,
            },
        ))

    return {
        "ok": len(violations) == 0,
        "format": "jsonl",
        "rows_a": len(rows_a),
        "rows_b": len(rows_b),
        "common_prefix_len": common_prefix_len,
        "trailing_extra_a": trailing_a,
        "trailing_extra_b": trailing_b,
        "diverged_rows": diverged_rows,
        "first_divergence": first_divergence,
        "process_info": process_info,
        "violations": [v.to_dict() for v in violations],
    }


def audit_simivo_replay(
    archive_path: Path,
    *,
    trace_csv_path: Path | None = None,
    allowed_rules_by_version: Mapping[int, frozenset[str] | set[str] | None] | None = None,
    expected_step_ms: int | None = 20,
) -> dict[str, Any]:
    """Validate a SIMIVO-REPLAY/1 or SIMIVO-REPLAY/2+ archive and cross-check its CSV trace."""
    violations: list[Violation] = []
    allowed_map = DEFAULT_ALLOWED_SIMIVO_RULES if allowed_rules_by_version is None else allowed_rules_by_version

    if not archive_path.is_file():
        violations.append(Violation("missing_archive", "error", f"Archive not found: {archive_path}", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    raw = archive_path.read_bytes()
    if not raw:
        violations.append(Violation("truncated_archive", "error", "Replay archive is empty", {"path": str(archive_path)}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}
    if len(raw) > SIMIVO_MAX_BYTES:
        violations.append(Violation(
            "archive_too_large",
            "error",
            f"Replay archive exceeds {SIMIVO_MAX_BYTES} bytes ({len(raw)} bytes)",
            {"bytes": len(raw)},
        ))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        violations.append(Violation("invalid_utf8", "error", f"Archive is not valid UTF-8: {exc}", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    parts = text.split("\n")
    if len(parts) < 4:
        violations.append(Violation(
            rule="truncated_archive",
            severity="error",
            message=f"Replay archive truncated: expected 3 newline-terminated lines, found {len(parts) - 1}",
            detail={"line_parts": len(parts)},
        ))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    magic_str, data_str, end_str = parts[0], parts[1], parts[2]
    if len(parts) > 4 or parts[3] != "":
        violations.append(Violation(
            rule="trailing_data",
            severity="error",
            message="Replay archive has trailing bytes or extra lines after END trailer",
            detail={"extra_parts": len(parts) - 4, "tail": parts[3][:80]},
        ))

    m_magic = SIMIVO_MAGIC_RE.match(magic_str)
    if not m_magic:
        violations.append(Violation(
            rule="unknown_replay_version",
            severity="error",
            message=f"Invalid replay magic header: {magic_str!r}",
            detail={"magic": magic_str},
        ))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}
    version = int(m_magic.group(1))

    expected_end = f"END {fnv1a64(data_str.encode('utf-8')):016x}"
    if not end_str.startswith("END "):
        violations.append(Violation(
            rule="truncated_archive",
            severity="error",
            message=f"Missing or malformed END trailer: {end_str!r}",
            detail={"end": end_str},
        ))
    elif end_str != expected_end:
        violations.append(Violation(
            rule="archive_checksum_mismatch",
            severity="error",
            message=f"Archive END checksum mismatch: got {end_str!r}, expected {expected_end!r}",
            detail={"actual": end_str, "expected": expected_end},
        ))

    if not data_str.lstrip().startswith("{"):
        violations.append(Violation(
            rule="invalid_archive_object",
            severity="error",
            message="Replay JSON payload must be a named-field JSON object",
            detail={},
        ))
        return {"ok": False, "version": version, "violations": [v.to_dict() for v in violations]}

    try:
        archive = _loads_strict(data_str)
    except (json.JSONDecodeError, ValueError) as exc:
        violations.append(Violation(
            rule="corrupt_archive_json",
            severity="error",
            message=f"Failed to parse replay JSON payload: {exc}",
            detail={},
        ))
        return {"ok": False, "version": version, "violations": [v.to_dict() for v in violations]}

    if not isinstance(archive, dict):
        violations.append(Violation("invalid_archive_object", "error", "Replay JSON root must be an object", {}))
        return {"ok": False, "version": version, "violations": [v.to_dict() for v in violations]}

    unknown_keys = set(archive.keys()) - SIMIVO_ARCHIVE_KEYS
    if unknown_keys:
        violations.append(Violation(
            rule="unknown_archive_fields",
            severity="error",
            message=f"Unknown top-level archive fields: {sorted(unknown_keys)}",
            detail={"unknown_fields": sorted(unknown_keys)},
        ))

    # Version & rule-tag validation.
    has_rules_key = "rules" in archive
    rules_val = archive.get("rules")
    if version == 1:
        if has_rules_key:
            violations.append(Violation(
                rule="invalid_rules_for_version",
                severity="error",
                message=f"SIMIVO-REPLAY/1 must omit 'rules' field (got {rules_val!r})",
                detail={"version": version, "rules": rules_val},
            ))
    else:
        if not has_rules_key or not isinstance(rules_val, str) or not rules_val.strip():
            violations.append(Violation(
                rule="invalid_rules_for_version",
                severity="error",
                message=f"SIMIVO-REPLAY/{version} requires a non-empty string 'rules' field (got {rules_val!r})",
                detail={"version": version, "rules": rules_val},
            ))
        elif version in allowed_map:
            allowed_rules = allowed_map[version]
            if allowed_rules is not None and rules_val not in allowed_rules:
                violations.append(Violation(
                    rule="unsupported_replay_rules",
                    severity="error",
                    message=(
                        f"Rules {rules_val!r} not allowed for SIMIVO-REPLAY/{version} "
                        f"(allowed: {sorted(allowed_rules)})"
                    ),
                    detail={"version": version, "rules": rules_val, "allowed": sorted(allowed_rules)},
                ))

    step_ms = archive.get("step_ms")
    steps = archive.get("steps")
    events = archive.get("events")
    frames = archive.get("frames")

    if expected_step_ms is not None and step_ms != expected_step_ms:
        violations.append(Violation(
            rule="invalid_step_clock",
            severity="error",
            message=f"Unexpected step_ms {step_ms!r}, expected {expected_step_ms}",
            detail={"actual": step_ms, "expected": expected_step_ms},
        ))
    if not isinstance(frames, list) or type(steps) is not int or not (1 <= steps <= SIMIVO_MAX_STEPS):
        violations.append(Violation(
            rule="invalid_replay_length",
            severity="error",
            message=f"Invalid replay steps={steps!r} or missing frames array",
            detail={"steps": steps},
        ))
        return {"ok": False, "version": version, "rules": rules_val, "violations": [v.to_dict() for v in violations]}

    if steps != len(frames):
        violations.append(Violation(
            rule="truncated_archive",
            severity="error",
            message=f"Archive declares steps={steps} but contains {len(frames)} frames",
            detail={"declared_steps": steps, "actual_frames": len(frames)},
        ))

    total_inputs = 0
    current_gen = 1
    for idx, frame in enumerate(frames, start=1):
        if not isinstance(frame, dict):
            violations.append(Violation("malformed_frame", "error", f"Frame {idx} is not an object", {"step": idx}))
            continue
        extra_f = set(frame.keys()) - SIMIVO_FRAME_KEYS
        if extra_f:
            violations.append(Violation(
                "unknown_frame_fields",
                "error",
                f"Frame {idx} has unknown fields: {sorted(extra_f)}",
                {"step": idx, "unknown_fields": sorted(extra_f)},
            ))
        if frame.get("step") != idx:
            violations.append(Violation(
                "out_of_order_step",
                "error",
                f"Frame index {idx} has out-of-order step={frame.get('step')!r}",
                {"expected_step": idx, "actual_step": frame.get("step")},
            ))
        inputs = frame.get("inputs")
        if not isinstance(inputs, list):
            violations.append(Violation("malformed_frame", "error", f"Frame {idx} missing inputs list", {"step": idx}))
            continue
        total_inputs += len(inputs)
        for ev_idx, ev in enumerate(inputs):
            if not isinstance(ev, dict) or len(ev) != 1:
                violations.append(Violation(
                    "malformed_input",
                    "error",
                    f"Frame {idx} input {ev_idx} must be a single-variant enum object",
                    {"step": idx, "input_index": ev_idx},
                ))
                continue
            if "Apply" in ev:
                payload = ev["Apply"]
                ev_gen = payload.get("generation") if isinstance(payload, dict) else None
                if ev_gen != current_gen:
                    violations.append(Violation(
                        "stale_generation_input",
                        "error",
                        f"Frame {idx} Apply input has generation={ev_gen!r}, expected {current_gen}",
                        {"step": idx, "input_index": ev_idx, "input_generation": ev_gen, "expected_generation": current_gen},
                    ))
            elif "Reset" in ev:
                payload = ev["Reset"]
                ev_gen = payload.get("generation") if isinstance(payload, dict) else None
                if ev_gen != current_gen:
                    violations.append(Violation(
                        "stale_generation_reset",
                        "error",
                        f"Frame {idx} Reset input has generation={ev_gen!r}, expected {current_gen}",
                        {"step": idx, "input_index": ev_idx, "input_generation": ev_gen, "expected_generation": current_gen},
                    ))
                else:
                    current_gen += 1
            else:
                violations.append(Violation(
                    "unknown_input_variant",
                    "error",
                    f"Frame {idx} input {ev_idx} has unknown variant: {list(ev.keys())}",
                    {"step": idx, "input_index": ev_idx},
                ))

    if type(events) is not int or events > SIMIVO_MAX_EVENTS or events != total_inputs:
        violations.append(Violation(
            rule="event_count_mismatch",
            severity="error",
            message=f"Archive declares events={events!r} but frames contain {total_inputs} inputs",
            detail={"declared_events": events, "actual_events": total_inputs},
        ))

    # Cross-check archive per-frame digests against CSV trace (detects middle-frame tamper and rule relabeling).
    trace_checked_rows = 0
    if trace_csv_path is not None:
        if not trace_csv_path.is_file():
            violations.append(Violation("missing_trace", "error", f"CSV trace not found: {trace_csv_path}", {}))
        else:
            csv_raw = trace_csv_path.read_bytes()
            csv_lines = csv_raw.split(b"\n")
            if len(csv_lines) < 3 or csv_lines[-1] != b"":
                violations.append(Violation(
                    rule="truncated_trace",
                    severity="error",
                    message="CSV trace is empty or missing trailing newline",
                    detail={"path": str(trace_csv_path)},
                ))
            else:
                data_lines = csv_lines[1:-1]
                trace_checked_rows = len(data_lines)
                if len(data_lines) != len(frames):
                    violations.append(Violation(
                        rule="trace_length_mismatch",
                        severity="error",
                        message=f"CSV trace has {len(data_lines)} rows but archive has {len(frames)} frames",
                        detail={"trace_rows": len(data_lines), "archive_frames": len(frames)},
                    ))
                effective_rules = None if version == 1 else (rules_val if isinstance(rules_val, str) else "")
                common = min(len(data_lines), len(frames))
                first_digest_fail: dict[str, Any] | None = None
                for idx in range(common):
                    row_bytes = data_lines[idx]
                    frame = frames[idx]
                    expected_digest = frame.get("expected")
                    computed = simivo_frame_digest(magic_str, effective_rules, row_bytes)
                    if expected_digest != computed:
                        relabel_matches: list[str] = []
                        if version >= 2 and fnv1a64(row_bytes) == expected_digest:
                            relabel_matches.append("SIMIVO-REPLAY/1 (no rules)")
                        for alt_ver, alt_rules in allowed_map.items():
                            if alt_rules is None:
                                continue
                            for alt_rule in sorted(alt_rules):
                                alt_magic = f"SIMIVO-REPLAY/{alt_ver}"
                                if (alt_magic, alt_rule) != (magic_str, effective_rules):
                                    if simivo_frame_digest(alt_magic, alt_rule, row_bytes) == expected_digest:
                                        relabel_matches.append(f"{alt_magic}:{alt_rule}")
                        info = {
                            "step": idx + 1,
                            "expected": expected_digest,
                            "computed": computed,
                            "magic": magic_str,
                            "rules": effective_rules,
                            "matched_other_envelope": relabel_matches,
                        }
                        if first_digest_fail is None:
                            first_digest_fail = info
                            if relabel_matches:
                                violations.append(Violation(
                                    rule="relabel_header_or_rules_detected",
                                    severity="error",
                                    message=(
                                        f"Frame {idx + 1} digest mismatches {magic_str} ({effective_rules!r}) "
                                        f"but matches {relabel_matches}: relabeled replay header/rules detected"
                                    ),
                                    detail=info,
                                ))
                            else:
                                violations.append(Violation(
                                    rule="frame_digest_mismatch",
                                    severity="error",
                                    message=(
                                        f"Frame {idx + 1} digest mismatch: archive expected {expected_digest!r}, "
                                        f"computed {computed!r}"
                                    ),
                                    detail=info,
                                ))

    return {
        "ok": len(violations) == 0,
        "magic": magic_str,
        "version": version,
        "rules": rules_val,
        "steps": steps,
        "events": events,
        "trace_checked_rows": trace_checked_rows,
        "violations": [v.to_dict() for v in violations],
    }


def _extract_command_id_refs(cmd: Any) -> list[tuple[str, Any]]:
    """Extract (field_name, id_or_handle) pairs referenced by a command object."""
    refs: list[tuple[str, Any]] = []
    if not isinstance(cmd, dict):
        return refs
    for key, val in cmd.items():
        if key in COMMAND_ID_SCALAR_KEYS and val is not None:
            refs.append((key, val))
        elif key in COMMAND_ID_LIST_KEYS and isinstance(val, list):
            for item in val:
                if item is not None:
                    refs.append((key, item))
        elif isinstance(val, dict):
            # Nested command payload (e.g. {"Apply": {"command": {...}}} or {"Move": {"units": [...]}}).
            refs.extend(_extract_command_id_refs(val))
    return refs


def _id_encoded_generation(ref: Any) -> tuple[int | None, Any]:
    """Return (encoded_generation_or_none, canonical_id_key) for an integer ID or handle dict."""
    if type(ref) is int:
        if ref >= (1 << 32):
            return (ref >> 32, ref)
        return (None, ref)
    if isinstance(ref, dict):
        gen = ref.get("generation", ref.get("gen"))
        if type(gen) is int:
            idx = ref.get("index", ref.get("id", ref.get("slot")))
            return (gen, ("handle", gen, idx))
    return (None, None)


def _check_single_command_receipt(
    *,
    location: dict[str, Any],
    current_gen: int,
    cmd: Any,
    receipt: Any,
    explicit_cmd_gen: int | None,
    allocated_ids: set[Any],
    current_gen_ids: set[Any],
    prior_gen_ids: set[Any],
    dead_ids: set[Any],
    violations: list[Violation],
) -> None:
    if not isinstance(receipt, dict):
        violations.append(Violation(
            "invalid_receipt_shape",
            "error",
            f"Receipt is not a JSON object at {location}",
            location,
        ))
        return
    ok = receipt.get("ok")
    err = receipt.get("error")
    alloc_id = receipt.get("id")
    if type(ok) is not bool:
        violations.append(Violation(
            "invalid_receipt_shape",
            "error",
            f"Receipt missing boolean 'ok' at {location}",
            {**location, "receipt": receipt},
        ))
        return
    if ok != (err is None):
        violations.append(Violation(
            "invalid_receipt_shape",
            "error",
            f"Ambiguous receipt (ok={ok}, error={err!r}) at {location}",
            {**location, "receipt": receipt},
        ))
    if not ok:
        if alloc_id is not None:
            violations.append(Violation(
                "invalid_receipt_shape",
                "error",
                f"Rejected receipt allocated an ID ({alloc_id!r}) at {location}",
                {**location, "receipt": receipt},
            ))
        return

    # Accepted receipt (`ok: true`) checks:
    cmd_gen = explicit_cmd_gen
    if cmd_gen is None and isinstance(cmd, dict) and type(cmd.get("generation")) is int:
        cmd_gen = cmd["generation"]
    if cmd_gen is not None and cmd_gen != current_gen:
        violations.append(Violation(
            rule="stale_generation_command_accepted",
            severity="error",
            message=(
                f"Stale-generation command (cmd_gen={cmd_gen}, active_gen={current_gen}) "
                f"was accepted as ok=true at {location}"
            ),
            detail={**location, "command_generation": cmd_gen, "active_generation": current_gen, "command": cmd},
        ))

    if alloc_id is not None:
        alloc_gen, alloc_key = _id_encoded_generation(alloc_id)
        if alloc_gen is not None and alloc_gen != current_gen:
            violations.append(Violation(
                rule="stale_generation_id_accepted",
                severity="error",
                message=(
                    f"Accepted receipt allocated ID {alloc_id!r} with generation={alloc_gen} "
                    f"during active generation={current_gen} at {location}"
                ),
                detail={**location, "allocated_id": alloc_id, "id_generation": alloc_gen, "active_generation": current_gen},
            ))
        if alloc_key is not None:
            if alloc_key in allocated_ids or alloc_key in prior_gen_ids or alloc_key in dead_ids:
                violations.append(Violation(
                    rule="reused_allocated_id",
                    severity="error",
                    message=f"Receipt with ok=true reused already-seen/old ID {alloc_id!r} at {location}",
                    detail={**location, "allocated_id": alloc_id},
                ))
            else:
                allocated_ids.add(alloc_key)

    for field_name, ref in _extract_command_id_refs(cmd):
        ref_gen, ref_key = _id_encoded_generation(ref)
        if ref_gen is not None and ref_gen != current_gen:
            violations.append(Violation(
                rule="stale_generation_id_accepted",
                severity="error",
                message=(
                    f"Accepted command (ok=true) referenced stale-generation ID {ref!r} "
                    f"(field={field_name}, id_gen={ref_gen}, active_gen={current_gen}) at {location}"
                ),
                detail={
                    **location,
                    "field": field_name,
                    "ref_id": ref,
                    "id_generation": ref_gen,
                    "active_generation": current_gen,
                },
            ))
        if ref_key is not None and ref_key in prior_gen_ids:
            violations.append(Violation(
                rule="stale_generation_id_accepted",
                severity="error",
                message=(
                    f"Accepted command (ok=true) referenced prior-generation ID {ref!r} "
                    f"(field={field_name}) at {location}"
                ),
                detail={**location, "field": field_name, "ref_id": ref, "active_generation": current_gen},
            ))
        if ref_key is not None and ref_key in dead_ids:
            violations.append(Violation(
                rule="stale_or_dead_id_accepted",
                severity="error",
                message=(
                    f"Accepted command (ok=true) referenced dead/destroyed ID {ref!r} "
                    f"(field={field_name}) at {location}"
                ),
                detail={**location, "field": field_name, "ref_id": ref},
            ))
        elif ref_key is not None and (ref_gen is None or ref_gen == current_gen):
            if ref_key not in prior_gen_ids:
                current_gen_ids.add(ref_key)


def audit_receipts(
    receipt_log_path: Path,
    *,
    expected_view_version: int | None = None,
) -> dict[str, Any]:
    """Audit receipt logs (tape.jsonl, exchange.jsonl[.gz], or generic JSONL) for stale gen/old IDs."""
    violations: list[Violation] = []
    records_checked = 0
    receipts_checked = 0

    if not receipt_log_path.is_file():
        violations.append(Violation("missing_receipt_log", "error", f"Receipt log not found: {receipt_log_path}", {}))
        return {"ok": False, "records_checked": 0, "receipts_checked": 0, "violations": [v.to_dict() for v in violations]}

    raw = _open_maybe_gzip_bytes(receipt_log_path)
    if not raw.strip():
        violations.append(Violation("empty_receipt_log", "error", f"Receipt log is empty: {receipt_log_path}", {}))
        return {"ok": False, "records_checked": 0, "receipts_checked": 0, "violations": [v.to_dict() for v in violations]}

    active_gen: int | None = None
    current_gen_ids: set[Any] = set()
    allocated_ids: set[Any] = set()
    prior_gen_ids: set[Any] = set()
    dead_ids: set[Any] = set()

    def advance_generation(new_gen: int) -> None:
        nonlocal active_gen
        if active_gen is not None and new_gen != active_gen:
            prior_gen_ids.update(current_gen_ids)
            current_gen_ids.clear()
            dead_ids.clear()
        active_gen = new_gen

    for lineno, raw_line in enumerate(raw.decode("utf-8").splitlines(), start=1):
        if not raw_line.strip():
            continue
        try:
            rec = _loads_strict(raw_line)
        except (json.JSONDecodeError, ValueError) as exc:
            violations.append(Violation("malformed_receipt_log", "error", f"Line {lineno} invalid JSON: {exc}", {"line": lineno}))
            continue

        # Format 1: Host exchange log `[request, response]`.
        if isinstance(rec, list) and len(rec) == 2 and isinstance(rec[0], dict) and isinstance(rec[1], dict):
            records_checked += 1
            req, resp = rec
            view = resp.get("view") if isinstance(resp.get("view"), dict) else {}
            if expected_view_version is not None and view and view.get("version") != expected_view_version:
                violations.append(Violation(
                    rule="incompatible_visible_view_version",
                    severity="error",
                    message=(
                        f"Host exchange line {lineno} VisibleView.version={view.get('version')!r}, "
                        f"expected {expected_view_version}"
                    ),
                    detail={"line": lineno, "actual_version": view.get("version"), "expected_version": expected_view_version},
                ))
            resp_gen = view.get("generation")
            req_gen = req.get("generation")
            pre_gen = active_gen
            if (
                req.get("reset")
                and resp.get("error") is None
                and pre_gen is not None
                and type(req_gen) is int
                and req_gen != pre_gen
            ):
                violations.append(Violation(
                    rule="stale_generation_command_accepted",
                    severity="error",
                    message=(
                        f"Host exchange line {lineno} accepted reset with stale generation={req_gen} "
                        f"during active generation={pre_gen} (error=None)"
                    ),
                    detail={"line": lineno, "request_generation": req_gen, "active_generation": pre_gen},
                ))
            if type(resp_gen) is int:
                if active_gen is None:
                    active_gen = resp_gen
                elif req.get("reset") and resp.get("error") is None:
                    advance_generation(resp_gen)
                elif resp_gen > active_gen:
                    advance_generation(resp_gen)
            eff_gen = active_gen if active_gen is not None else 1
            cmds = req.get("commands") or []
            rcpts = resp.get("receipts") or []

            # If request generation != active generation (and not a clean reset), response must reject it.
            if (
                type(req_gen) is int
                and req_gen != eff_gen
                and not req.get("reset")
                and resp.get("error") is None
            ):
                violations.append(Violation(
                    rule="stale_generation_command_accepted",
                    severity="error",
                    message=(
                        f"Host exchange line {lineno} accepted request with stale generation={req_gen} "
                        f"during active generation={eff_gen} (error=None)"
                    ),
                    detail={"line": lineno, "request_generation": req_gen, "active_generation": eff_gen},
                ))

            for idx, (cmd, rcpt) in enumerate(zip(cmds, rcpts)):
                receipts_checked += 1
                before_len = len(allocated_ids)
                _check_single_command_receipt(
                    location={"line": lineno, "index": idx},
                    current_gen=eff_gen,
                    cmd=cmd,
                    receipt=rcpt,
                    explicit_cmd_gen=req_gen if type(req_gen) is int else None,
                    allocated_ids=allocated_ids,
                    current_gen_ids=current_gen_ids,
                    prior_gen_ids=prior_gen_ids,
                    dead_ids=dead_ids,
                    violations=violations,
                )
                if len(allocated_ids) > before_len and isinstance(rcpt, dict) and rcpt.get("id") is not None:
                    _, key = _id_encoded_generation(rcpt["id"])
                    if key is not None:
                        current_gen_ids.add(key)

            for ev in view.get("events", []):
                if isinstance(ev, dict) and ev.get("kind") in ("death", "despawn", "destroy"):
                    _, key = _id_encoded_generation(ev.get("id"))
                    if key is not None:
                        dead_ids.add(key)
            for actor in view.get("actors", []):
                if isinstance(actor, dict):
                    _, key = _id_encoded_generation(actor.get("id"))
                    if key is not None:
                        current_gen_ids.add(key)
            continue

        if not isinstance(rec, dict):
            continue
        if _is_jsonl_header(rec):
            if type(rec.get("generation")) is int:
                active_gen = rec["generation"]
            continue
        if _is_jsonl_footer(rec):
            continue

        records_checked += 1
        row_gen = rec.get("generation")
        if type(row_gen) is int:
            advance_generation(row_gen)
        eff_gen = active_gen if active_gen is not None else 1
        tick = rec.get("tick")

        # Format 2: ember-host `tape.jsonl` row with west/east command lists and receipts[0..2].
        if "receipts" in rec and isinstance(rec["receipts"], list) and ("west" in rec or "east" in rec):
            sides_cmds = [rec.get("west", []), rec.get("east", [])]
            sides_rcpts = rec["receipts"]
            if len(sides_rcpts) != 2:
                violations.append(Violation(
                    "invalid_receipt_shape",
                    "error",
                    f"Tape line {lineno} expected 2 side receipt lists, got {len(sides_rcpts)}",
                    {"line": lineno, "tick": tick},
                ))
            else:
                for side_idx, (cmds, rcpts) in enumerate(zip(sides_cmds, sides_rcpts)):
                    if len(cmds) != len(rcpts):
                        violations.append(Violation(
                            "invalid_receipt_shape",
                            "error",
                            f"Tape line {lineno} side {side_idx} command/receipt count mismatch ({len(cmds)} vs {len(rcpts)})",
                            {"line": lineno, "tick": tick, "side": side_idx},
                        ))
                        continue
                    for idx, (cmd, rcpt) in enumerate(zip(cmds, rcpts)):
                        receipts_checked += 1
                        before_len = len(allocated_ids)
                        _check_single_command_receipt(
                            location={"line": lineno, "tick": tick, "side": side_idx, "index": idx},
                            current_gen=eff_gen,
                            cmd=cmd,
                            receipt=rcpt,
                            explicit_cmd_gen=None,
                            allocated_ids=allocated_ids,
                            current_gen_ids=current_gen_ids,
                            prior_gen_ids=prior_gen_ids,
                            dead_ids=dead_ids,
                            violations=violations,
                        )
                        if len(allocated_ids) > before_len and isinstance(rcpt, dict) and rcpt.get("id") is not None:
                            _, key = _id_encoded_generation(rcpt["id"])
                            if key is not None:
                                current_gen_ids.add(key)

        # Format 3: Generic receipt record `{"generation": G, "command": ..., "receipt": ...}` or `commands`+`receipts`.
        elif "receipt" in rec:
            receipts_checked += 1
            cmd_gen = rec.get("command_generation", rec.get("request_generation"))
            _check_single_command_receipt(
                location={"line": lineno, "tick": tick},
                current_gen=eff_gen,
                cmd=rec.get("command", {}),
                receipt=rec["receipt"],
                explicit_cmd_gen=cmd_gen if type(cmd_gen) is int else None,
                allocated_ids=allocated_ids,
                current_gen_ids=current_gen_ids,
                prior_gen_ids=prior_gen_ids,
                dead_ids=dead_ids,
                violations=violations,
            )
            rcpt = rec["receipt"]
            if isinstance(rcpt, dict) and rcpt.get("ok") is True and rcpt.get("id") is not None:
                _, key = _id_encoded_generation(rcpt["id"])
                if key is not None:
                    current_gen_ids.add(key)
        elif "commands" in rec and "receipts" in rec and isinstance(rec["receipts"], list):
            cmd_gen = rec.get("command_generation", rec.get("request_generation"))
            cmds = rec["commands"]
            rcpts = rec["receipts"]
            if len(cmds) != len(rcpts):
                violations.append(Violation(
                    "invalid_receipt_shape",
                    "error",
                    f"Line {lineno} command/receipt count mismatch ({len(cmds)} vs {len(rcpts)})",
                    {"line": lineno, "tick": tick},
                ))
            else:
                for idx, (cmd, rcpt) in enumerate(zip(cmds, rcpts)):
                    receipts_checked += 1
                    _check_single_command_receipt(
                        location={"line": lineno, "tick": tick, "index": idx},
                        current_gen=eff_gen,
                        cmd=cmd,
                        receipt=rcpt,
                        explicit_cmd_gen=cmd_gen if type(cmd_gen) is int else None,
                        allocated_ids=allocated_ids,
                        current_gen_ids=current_gen_ids,
                        prior_gen_ids=prior_gen_ids,
                        dead_ids=dead_ids,
                        violations=violations,
                    )
                    if isinstance(rcpt, dict) and rcpt.get("ok") is True and rcpt.get("id") is not None:
                        _, key = _id_encoded_generation(rcpt["id"])
                        if key is not None:
                            current_gen_ids.add(key)

        for ev in rec.get("events", []):
            if isinstance(ev, dict):
                kind = ev.get("kind")
                ev_id = ev.get("id")
                _, key = _id_encoded_generation(ev_id)
                if kind in ("death", "despawn", "destroy") and key is not None:
                    dead_ids.add(key)
                elif kind in ("spawn", "build") and key is not None:
                    current_gen_ids.add(key)

    return {
        "ok": len(violations) == 0,
        "records_checked": records_checked,
        "receipts_checked": receipts_checked,
        "violations": [v.to_dict() for v in violations],
    }


def audit_jsonl_tape(
    tape_path: Path,
    *,
    summary_path: Path | None = None,
    expected_format: str | None = None,
    expected_version: int | None = None,
    expected_rules: str | None = None,
    ember_r7: bool = False,
    rule_manifest_path: Path | None = None,
) -> dict[str, Any]:
    """Validate an ember-host / R7 JSONL tape envelope, checksum, rule version, summary, and receipts."""
    violations: list[Violation] = []
    if ember_r7:
        if expected_format is None:
            expected_format = EMBER_R7_FORMAT
        if expected_version is None:
            expected_version = EMBER_VISIBLE_VIEW_VERSION
        if expected_rules is None:
            expected_rules = EMBER_R7_RULES

    if not tape_path.is_file():
        violations.append(Violation("missing_tape", "error", f"JSONL tape not found: {tape_path}", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    raw = tape_path.read_bytes()
    if not raw:
        violations.append(Violation("empty_trace", "error", f"JSONL tape is empty: {tape_path}", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}
    if not raw.endswith(b"\n"):
        violations.append(Violation("truncated_archive", "error", "JSONL tape missing terminating newline", {}))

    rule_manifest: dict[str, Any] | None = None
    if rule_manifest_path is not None:
        if not rule_manifest_path.is_file():
            violations.append(Violation("missing_rule_manifest", "error", f"Rule manifest not found: {rule_manifest_path}", {}))
        else:
            try:
                rule_manifest = _loads_strict(rule_manifest_path.read_bytes())
            except (OSError, ValueError) as exc:
                violations.append(Violation("invalid_rule_manifest", "error", f"Invalid rule manifest: {exc}", {}))

    stream = io.BytesIO(raw)
    header_bytes = stream.readline()
    try:
        header = _loads_strict(header_bytes)
    except (json.JSONDecodeError, ValueError) as exc:
        violations.append(Violation("corrupt_header", "error", f"Invalid JSONL tape header: {exc}", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    if not isinstance(header, dict) or "format" not in header:
        violations.append(Violation("missing_header", "error", "First JSONL line is not a valid tape header", {}))
        return {"ok": False, "violations": [v.to_dict() for v in violations]}

    header_fmt = header.get("format")
    header_rules = header.get("rules", header.get("rule_version"))

    # Strict R6 vs R7 Ember Basin replay isolation & anti-relabel rules.
    if ember_r7:
        if header_fmt == EMBER_R6_FORMAT:
            violations.append(Violation(
                rule="r6_r7_format_mixing_or_relabel",
                severity="error",
                message=(
                    f"Legacy R6 format {EMBER_R6_FORMAT!r} is strictly rejected for R7 tapes "
                    f"(expected format={EMBER_R7_FORMAT!r}, rules={EMBER_R7_RULES!r})"
                ),
                detail={"actual_format": header_fmt, "expected_format": EMBER_R7_FORMAT, "actual_rules": header_rules},
            ))
        elif header_fmt != expected_format:
            violations.append(Violation(
                rule="unexpected_tape_format",
                severity="error",
                message=f"Tape format {header_fmt!r} != expected {expected_format!r}",
                detail={"actual": header_fmt, "expected": expected_format},
            ))
        if header_rules != expected_rules:
            violations.append(Violation(
                rule="r6_r7_format_mixing_or_relabel",
                severity="error",
                message=f"R7 tape requires rules={expected_rules!r} (got {header_rules!r})",
                detail={"actual_rules": header_rules, "expected_rules": expected_rules, "format": header_fmt},
            ))
    else:
        if expected_format is not None and header_fmt != expected_format:
            rule_id = (
                "r6_r7_format_mixing_or_relabel"
                if {header_fmt, expected_format} == {EMBER_R6_FORMAT, EMBER_R7_FORMAT}
                else "unexpected_tape_format"
            )
            violations.append(Violation(
                rule=rule_id,
                severity="error",
                message=f"Tape format {header_fmt!r} != expected {expected_format!r}",
                detail={"actual": header_fmt, "expected": expected_format},
            ))
        if expected_rules is not None and header_rules != expected_rules:
            violations.append(Violation(
                rule="unexpected_tape_rules",
                severity="error",
                message=f"Tape rules {header_rules!r} != expected {expected_rules!r}",
                detail={"actual": header_rules, "expected": expected_rules},
            ))
        # Even without --ember-r7, catch inconsistent self-contradicting R6/R7 headers.
        if header_fmt == EMBER_R6_FORMAT and header_rules is not None:
            violations.append(Violation(
                rule="r6_r7_format_mixing_or_relabel",
                severity="error",
                message=f"Legacy R6 format {EMBER_R6_FORMAT!r} must not carry R7 rules={header_rules!r}",
                detail={"format": header_fmt, "rules": header_rules},
            ))
        if header_fmt == EMBER_R7_FORMAT and not isinstance(header_rules, str):
            violations.append(Violation(
                rule="r6_r7_format_mixing_or_relabel",
                severity="error",
                message=f"R7 format {EMBER_R7_FORMAT!r} requires a string rules field (got {header_rules!r})",
                detail={"format": header_fmt, "rules": header_rules},
            ))

    if expected_version is not None and header.get("version") != expected_version:
        violations.append(Violation(
            "unexpected_tape_version",
            "error",
            f"Tape version {header.get('version')!r} != expected {expected_version!r}",
            {"actual": header.get("version"), "expected": expected_version},
        ))

    # Optional rule-version manifest binding (format/version/rules/header/tape digest).
    if isinstance(rule_manifest, dict):
        mf_format = rule_manifest.get("format")
        mf_version = rule_manifest.get("version")
        mf_rules = rule_manifest.get("rules", rule_manifest.get("rule_version"))
        if mf_format is not None and header.get("format") != mf_format:
            violations.append(Violation(
                "relabel_header_or_rules_detected",
                "error",
                f"Tape format {header.get('format')!r} contradicts rule manifest {mf_format!r}",
                {"actual": header.get("format"), "manifest": mf_format},
            ))
        if mf_version is not None and header.get("version") != mf_version:
            violations.append(Violation(
                "relabel_header_or_rules_detected",
                "error",
                f"Tape version {header.get('version')!r} contradicts rule manifest {mf_version!r}",
                {"actual": header.get("version"), "manifest": mf_version},
            ))
        if mf_rules is not None and header_rules != mf_rules:
            violations.append(Violation(
                "relabel_header_or_rules_detected",
                "error",
                f"Tape rules {header_rules!r} contradicts rule manifest {mf_rules!r}",
                {"actual": header_rules, "manifest": mf_rules},
            ))
        if "tape_sha256" in rule_manifest:
            actual_sha = hashlib.sha256(raw).hexdigest()
            if actual_sha != str(rule_manifest["tape_sha256"]).lower():
                violations.append(Violation(
                    "tape_manifest_hash_mismatch",
                    "error",
                    f"Tape SHA-256 {actual_sha} != rule manifest {rule_manifest['tape_sha256']}",
                    {"actual": actual_sha, "expected": rule_manifest["tape_sha256"]},
                ))

    checksum = fnv1a64(header_bytes, FNV_OFFSET)
    footer: dict[str, Any] | None = None
    frame_count = 0
    expected_tick = 0
    current_gen = header.get("generation", 1)
    last_outcome = "running"
    last_hash: str | None = None
    limit = header.get("limit")
    manifest_frame_digests = (
        rule_manifest.get("frame_digests")
        if isinstance(rule_manifest, dict) and isinstance(rule_manifest.get("frame_digests"), list)
        else None
    )

    lineno = 1
    while True:
        line_bytes = stream.readline()
        if not line_bytes:
            break
        lineno += 1
        try:
            obj = _loads_strict(line_bytes)
        except (json.JSONDecodeError, ValueError) as exc:
            violations.append(Violation("corrupt_jsonl_row", "error", f"Line {lineno} invalid JSON: {exc}", {"line": lineno}))
            continue

        if footer is not None:
            violations.append(Violation("trailing_data", "error", f"Trailing record after footer at line {lineno}", {"line": lineno}))
            continue

        if _is_jsonl_footer(obj):
            footer = obj
            expected_footer_checksum = f"{checksum:016x}"
            if footer.get("end") != frame_count or footer.get("checksum") != expected_footer_checksum:
                violations.append(Violation(
                    rule="tape_checksum_mismatch",
                    severity="error",
                    message=(
                        f"Tape footer mismatch: got end={footer.get('end')!r}, checksum={footer.get('checksum')!r}; "
                        f"expected end={frame_count}, checksum={expected_footer_checksum!r}"
                    ),
                    detail={
                        "actual_end": footer.get("end"),
                        "expected_end": frame_count,
                        "actual_checksum": footer.get("checksum"),
                        "expected_checksum": expected_footer_checksum,
                    },
                ))
            continue

        if not isinstance(obj, dict):
            violations.append(Violation("corrupt_jsonl_row", "error", f"Frame line {lineno} is not a JSON object", {"line": lineno}))
            continue

        if last_outcome != "running":
            violations.append(Violation(
                rule="post_terminal_step",
                severity="error",
                message=f"Extra frame at line {lineno} after terminal outcome {last_outcome!r}",
                detail={"line": lineno, "outcome": last_outcome},
            ))

        row_gen = obj.get("generation")
        row_tick = obj.get("tick")
        if type(row_gen) is int and type(current_gen) is int and row_gen > current_gen:
            current_gen = row_gen
            expected_tick = 0
        if row_gen != current_gen or row_tick != expected_tick:
            violations.append(Violation(
                rule="clock_or_generation_mismatch",
                severity="error",
                message=(
                    f"Line {lineno} clock mismatch: got (gen={row_gen!r}, tick={row_tick!r}), "
                    f"expected (gen={current_gen!r}, tick={expected_tick})"
                ),
                detail={"line": lineno, "actual_gen": row_gen, "actual_tick": row_tick, "expected_gen": current_gen, "expected_tick": expected_tick},
            ))

        # Check optional per-frame rule-bound digest if present in row or rule_manifest.
        if "frame_digest" in obj:
            row_copy = {k: v for k, v in obj.items() if k != "frame_digest"}
            canonical = json.dumps(row_copy, separators=(",", ":"), sort_keys=True).encode("utf-8")
            tag = f"{header.get('format')}/{header.get('version')}/{header_rules or ''}\n".encode("utf-8")
            computed_fd = f"{fnv1a64(tag + canonical):016x}"
            if obj["frame_digest"] != computed_fd:
                legacy_tag = f"{EMBER_R6_FORMAT}/{header.get('version')}/\n".encode("utf-8")
                legacy_fd = f"{fnv1a64(legacy_tag + canonical):016x}"
                if obj["frame_digest"] == legacy_fd:
                    violations.append(Violation(
                        rule="r6_r7_format_mixing_or_relabel",
                        severity="error",
                        message=(
                            f"Frame {frame_count} (tick={row_tick}) digest matches legacy R6 {EMBER_R6_FORMAT!r} "
                            f"rather than {header.get('format')!r}/{header_rules!r}: relabeled R6 tape detected"
                        ),
                        detail={"row_index": frame_count, "tick": row_tick, "actual": obj["frame_digest"], "expected": computed_fd},
                    ))
                else:
                    violations.append(Violation(
                        rule="frame_digest_mismatch",
                        severity="error",
                        message=(
                            f"Frame {frame_count} (tick={row_tick}) frame_digest mismatch: "
                            f"got {obj['frame_digest']!r}, expected {computed_fd!r} (tampered frame or relabeled rules)"
                        ),
                        detail={"row_index": frame_count, "tick": row_tick, "actual": obj["frame_digest"], "expected": computed_fd},
                    ))
        if manifest_frame_digests is not None and frame_count < len(manifest_frame_digests):
            row_hash_actual = f"{fnv1a64(line_bytes):016x}"
            expected_mf_digest = str(manifest_frame_digests[frame_count]).lower()
            if row_hash_actual != expected_mf_digest:
                violations.append(Violation(
                    rule="frame_digest_mismatch",
                    severity="error",
                    message=f"Frame {frame_count} (tick={row_tick}) does not match rule manifest frame digest",
                    detail={"row_index": frame_count, "tick": row_tick, "actual": row_hash_actual, "expected": expected_mf_digest},
                ))

        checksum = fnv1a64(line_bytes, checksum)
        frame_count += 1
        expected_tick += 1
        last_outcome = str(obj.get("outcome", "running"))
        last_hash = obj.get("hash")

    if frame_count == 0:
        violations.append(Violation("empty_trace", "error", "JSONL tape has 0 frame rows", {}))
    if footer is None:
        violations.append(Violation("truncated_archive", "error", "JSONL tape missing END checksum footer", {"frames": frame_count}))
    if type(limit) is int and last_outcome == "running" and frame_count < limit:
        violations.append(Violation(
            rule="truncated_recording",
            severity="error",
            message=f"JSONL tape ended prematurely while still running at {frame_count} < limit {limit}",
            detail={"frames": frame_count, "limit": limit},
        ))

    # Cross-check summary.json if supplied.
    if summary_path is not None:
        if not summary_path.is_file():
            violations.append(Violation("missing_summary", "error", f"Summary JSON not found: {summary_path}", {}))
        else:
            try:
                summary = _loads_strict(summary_path.read_bytes())
                checks_pairs = [
                    ("version", header.get("version"), summary.get("version")),
                    ("seed", header.get("seed"), summary.get("seed")),
                    ("steps", frame_count, summary.get("steps")),
                    ("outcome", last_outcome, summary.get("outcome")),
                    ("hash", last_hash, summary.get("hash")),
                    ("checksum", f"{checksum:016x}", summary.get("checksum")),
                ]
                summary_fmt = summary.get("format")
                summary_rules = summary.get("rules", summary.get("rule_version"))
                if ember_r7:
                    if summary_fmt != EMBER_R7_FORMAT:
                        violations.append(Violation(
                            rule="r6_r7_format_mixing_or_relabel",
                            severity="error",
                            message=(
                                f"R7 summary.json requires format={EMBER_R7_FORMAT!r} "
                                f"(got {summary_fmt!r})"
                            ),
                            detail={"field": "format", "expected": EMBER_R7_FORMAT, "actual": summary_fmt},
                        ))
                    if summary_rules != EMBER_R7_RULES:
                        violations.append(Violation(
                            rule="r6_r7_format_mixing_or_relabel",
                            severity="error",
                            message=(
                                f"R7 summary.json requires rules={EMBER_R7_RULES!r} "
                                f"(got {summary_rules!r})"
                            ),
                            detail={"field": "rules", "expected": EMBER_R7_RULES, "actual": summary_rules},
                        ))
                else:
                    if summary_fmt is not None and summary_fmt != header_fmt:
                        rule_id = (
                            "r6_r7_format_mixing_or_relabel"
                            if {summary_fmt, header_fmt} == {EMBER_R6_FORMAT, EMBER_R7_FORMAT}
                            else "relabel_header_or_rules_detected"
                        )
                        violations.append(Violation(
                            rule=rule_id,
                            severity="error",
                            message=f"summary.json format {summary_fmt!r} contradicts tape format {header_fmt!r}",
                            detail={"field": "format", "tape_value": header_fmt, "summary_value": summary_fmt},
                        ))
                    if header_rules is not None or summary_rules is not None:
                        checks_pairs.append(("rules", header_rules, summary_rules))
                for key, expected_val, actual_val in checks_pairs:
                    if expected_val != actual_val:
                        rule_id = "relabel_header_or_rules_detected" if key in ("version", "rules") else "summary_mismatch"
                        violations.append(Violation(
                            rule=rule_id,
                            severity="error",
                            message=f"summary.json field '{key}' mismatch: tape={expected_val!r}, summary={actual_val!r}",
                            detail={"field": key, "tape_value": expected_val, "summary_value": actual_val},
                        ))
            except (OSError, ValueError) as exc:
                violations.append(Violation("corrupt_summary", "error", f"Failed to parse summary.json: {exc}", {}))

    # Always run receipt stale-generation / old-ID audit on the tape.
    receipt_audit = audit_receipts(tape_path)
    for v in receipt_audit["violations"]:
        violations.append(Violation(v["rule"], v["severity"], v["message"], v["detail"]))

    return {
        "ok": len(violations) == 0,
        "format": header.get("format"),
        "version": header.get("version"),
        "rules": header_rules,
        "frames": frame_count,
        "checksum": f"{checksum:016x}",
        "final_hash": last_hash,
        "outcome": last_outcome,
        "receipts_checked": receipt_audit["receipts_checked"],
        "violations": [v.to_dict() for v in violations],
    }


def audit_ember_r7_tape(
    tape_path: Path,
    *,
    summary_path: Path | None = None,
    rule_manifest_path: Path | None = None,
) -> dict[str, Any]:
    """Convenience wrapper enforcing R7 Ember Basin replay contract (format='ember-basin-r7', rules='ember-basin-r7-v1', version=1)."""
    return audit_jsonl_tape(
        tape_path,
        summary_path=summary_path,
        ember_r7=True,
        rule_manifest_path=rule_manifest_path,
    )


def build_evidence_manifest(
    files: Sequence[Path],
    *,
    base_dir: Path | None = None,
    round_tag: str | None = None,
) -> dict[str, Any]:
    """Create a deterministic SHA-256 baseline evidence manifest for frozen archives."""
    entries = []
    resolved_base = base_dir.resolve() if base_dir is not None else None
    for p in files:
        rp = p.resolve()
        rel = rp.relative_to(resolved_base).as_posix() if resolved_base is not None else rp.as_posix()
        entry: dict[str, Any] = {
            "path": rel,
            "sha256": sha256_file(rp),
            "bytes": rp.stat().st_size,
        }
        if round_tag is not None:
            entry["round"] = round_tag
        entries.append(entry)
    return {
        "schema_version": "r7-evidence-manifest/1",
        "files": entries,
    }


def verify_evidence_manifest(
    manifest_path: Path,
    *,
    base_dir: Path | None = None,
) -> dict[str, Any]:
    """Verify archived R5/R6 baseline evidence files remain bit-for-bit unaltered."""
    violations: list[Violation] = []
    verified: list[dict[str, Any]] = []

    if not manifest_path.is_file():
        violations.append(Violation("missing_manifest", "error", f"Evidence manifest not found: {manifest_path}", {}))
        return {"ok": False, "verified_count": 0, "verified": [], "violations": [v.to_dict() for v in violations]}

    try:
        data = _loads_strict(manifest_path.read_bytes())
    except (OSError, ValueError) as exc:
        violations.append(Violation("corrupt_manifest", "error", f"Failed to parse evidence manifest: {exc}", {}))
        return {"ok": False, "verified_count": 0, "verified": [], "violations": [v.to_dict() for v in violations]}

    root = base_dir.resolve() if base_dir is not None else manifest_path.resolve().parent
    entries: list[dict[str, Any]] = []

    if isinstance(data, dict) and "files" in data:
        raw_files = data["files"]
        if isinstance(raw_files, list):
            entries = [e for e in raw_files if isinstance(e, dict)]
        elif isinstance(raw_files, dict):
            for k, v in raw_files.items():
                if isinstance(v, str):
                    entries.append({"path": k, "sha256": v})
                elif isinstance(v, dict):
                    entries.append({"path": k, **v})
    elif isinstance(data, dict):
        for k, v in data.items():
            if k == "schema_version":
                continue
            if isinstance(v, str):
                entries.append({"path": k, "sha256": v})
            elif isinstance(v, dict):
                entries.append({"path": k, **v})

    if not entries:
        violations.append(Violation(
            rule="empty_manifest",
            severity="error",
            message=f"Evidence manifest contains 0 entries: {manifest_path}",
            detail={"manifest": str(manifest_path)},
        ))
        return {"ok": False, "verified_count": 0, "verified": [], "violations": [v.to_dict() for v in violations]}

    for entry in entries:
        raw_path = entry.get("path")
        expected_sha = str(entry.get("sha256", "")).lower()
        expected_bytes = entry.get("bytes")
        round_tag = entry.get("round")

        if not isinstance(raw_path, str) or not raw_path.strip() or not HEX64_RE.match(expected_sha):
            violations.append(Violation(
                rule="invalid_manifest_entry",
                severity="error",
                message=f"Invalid manifest entry: {entry!r}",
                detail={"entry": entry},
            ))
            continue

        target = Path(raw_path)
        if not target.is_absolute():
            target = root / target

        if not target.exists():
            violations.append(Violation(
                rule="evidence_missing",
                severity="error",
                message=f"Archived baseline evidence file missing: {raw_path}",
                detail={"path": raw_path, "resolved": str(target), "round": round_tag},
            ))
            continue
        if not target.is_file():
            violations.append(Violation(
                rule="evidence_not_file",
                severity="error",
                message=f"Archived baseline evidence path is not a regular file: {raw_path}",
                detail={"path": raw_path, "resolved": str(target), "round": round_tag},
            ))
            continue

        actual_bytes = target.stat().st_size
        actual_sha = sha256_file(target)
        ok_entry = True
        if expected_bytes is not None and actual_bytes != expected_bytes:
            ok_entry = False
            violations.append(Violation(
                rule="evidence_size_mismatch",
                severity="error",
                message=(
                    f"Archived baseline evidence size altered for {raw_path}: "
                    f"expected {expected_bytes} bytes, got {actual_bytes}"
                ),
                detail={
                    "path": raw_path,
                    "round": round_tag,
                    "expected_bytes": expected_bytes,
                    "actual_bytes": actual_bytes,
                },
            ))
        if actual_sha != expected_sha:
            ok_entry = False
            violations.append(Violation(
                rule="evidence_hash_mismatch",
                severity="error",
                message=(
                    f"Archived baseline evidence tampered for {raw_path}: "
                    f"expected sha256 {expected_sha}, got {actual_sha}"
                ),
                detail={
                    "path": raw_path,
                    "round": round_tag,
                    "expected_sha256": expected_sha,
                    "actual_sha256": actual_sha,
                },
            ))
        if ok_entry:
            verified.append({
                "path": raw_path,
                "round": round_tag,
                "sha256": actual_sha,
                "bytes": actual_bytes,
            })

    return {
        "ok": len(violations) == 0,
        "verified_count": len(verified),
        "verified": verified,
        "violations": [v.to_dict() for v in violations],
    }


def _parse_allow_rule_arg(spec: str) -> tuple[int, str]:
    if ":" not in spec:
        raise argparse.ArgumentTypeError("Expected --allow-rule in format '<version>:<rule_id>'")
    ver_s, rule = spec.split(":", 1)
    try:
        ver = int(ver_s)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid version integer in --allow-rule: {ver_s!r}") from exc
    if ver < 2 or not rule.strip():
        raise argparse.ArgumentTypeError("Version must be >= 2 and rule_id must be non-empty")
    return ver, rule.strip()


def run_audit(
    *,
    trace_a: Path | None = None,
    trace_b: Path | None = None,
    trace_format: str = "auto",
    run_meta_a: Path | None = None,
    run_meta_b: Path | None = None,
    simivo_archive: Path | None = None,
    simivo_trace_csv: Path | None = None,
    allowed_simivo_rules: Mapping[int, frozenset[str] | set[str] | None] | None = None,
    jsonl_tape: Path | None = None,
    jsonl_summary: Path | None = None,
    jsonl_expected_format: str | None = None,
    jsonl_expected_version: int | None = None,
    jsonl_expected_rules: str | None = None,
    ember_r7: bool = False,
    jsonl_rule_manifest: Path | None = None,
    receipt_log: Path | None = None,
    expected_view_version: int | None = None,
    evidence_manifest: Path | None = None,
    evidence_base_dir: Path | None = None,
) -> dict[str, Any]:
    """Run all requested R7 replay diff, anti-tamper, receipt, and evidence checks."""
    checks: dict[str, Any] = {}
    all_violations: list[dict[str, Any]] = []

    if trace_a is not None or trace_b is not None:
        if trace_a is None or trace_b is None:
            v = Violation("missing_trace_pair", "error", "Both --trace-a and --trace-b are required for diff", {})
            checks["trace_diff"] = {"ok": False, "violations": [v.to_dict()]}
            all_violations.append(v.to_dict())
        else:
            diff_res = compare_traces(
                trace_a,
                trace_b,
                fmt=trace_format,
                run_meta_a=run_meta_a,
                run_meta_b=run_meta_b,
            )
            checks["trace_diff"] = diff_res
            all_violations.extend(diff_res["violations"])

    if simivo_archive is not None:
        csv_ref = simivo_trace_csv if simivo_trace_csv is not None else trace_a
        sr_res = audit_simivo_replay(
            simivo_archive,
            trace_csv_path=csv_ref,
            allowed_rules_by_version=allowed_simivo_rules,
        )
        checks["simivo_replay"] = sr_res
        all_violations.extend(sr_res["violations"])

    if jsonl_tape is not None:
        jt_res = audit_jsonl_tape(
            jsonl_tape,
            summary_path=jsonl_summary,
            expected_format=jsonl_expected_format,
            expected_version=jsonl_expected_version,
            expected_rules=jsonl_expected_rules,
            ember_r7=ember_r7,
            rule_manifest_path=jsonl_rule_manifest,
        )
        checks["jsonl_tape"] = jt_res
        all_violations.extend(jt_res["violations"])

    if receipt_log is not None:
        eff_view_ver = expected_view_version if expected_view_version is not None else (EMBER_VISIBLE_VIEW_VERSION if ember_r7 else None)
        rc_res = audit_receipts(receipt_log, expected_view_version=eff_view_ver)
        checks["receipts"] = rc_res
        all_violations.extend(rc_res["violations"])

    if evidence_manifest is not None:
        ev_res = verify_evidence_manifest(evidence_manifest, base_dir=evidence_base_dir)
        checks["evidence_manifest"] = ev_res
        all_violations.extend(ev_res["violations"])

    return {
        "schema_version": SCHEMA_VERSION,
        "ok": len(all_violations) == 0,
        "checks": checks,
        "violations": all_violations,
    }


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Audit Simivo R7 cross-process traces, replay archives, receipts, and R5/R6 evidence hashes."
    )
    parser.add_argument("--trace-a", type=Path, help="First process trace file (CSV or JSONL)")
    parser.add_argument("--trace-b", type=Path, help="Second independent process trace file (CSV or JSONL)")
    parser.add_argument("--format", choices=("auto", "csv", "jsonl"), default="auto", help="Trace format")
    parser.add_argument("--run-meta-a", type=Path, help="Optional run metadata JSON with PID for trace A")
    parser.add_argument("--run-meta-b", type=Path, help="Optional run metadata JSON with PID for trace B")
    parser.add_argument("--simivo-archive", type=Path, help="SIMIVO-REPLAY/1 or /2+ archive file to audit")
    parser.add_argument("--simivo-trace-csv", type=Path, help="CSV trace paired with --simivo-archive (defaults to --trace-a)")
    parser.add_argument(
        "--allow-rule",
        action="append",
        type=_parse_allow_rule_arg,
        default=[],
        help="Register an allowed replay rule for version >= 2 as '<version>:<rule_id>' (repeatable)",
    )
    parser.add_argument("--jsonl-tape", type=Path, help="JSONL tape file (e.g. ember-host tape.jsonl) to audit")
    parser.add_argument("--jsonl-summary", type=Path, help="Optional summary.json paired with --jsonl-tape")
    parser.add_argument("--jsonl-format", type=str, default=None, help="Expected header.format for --jsonl-tape")
    parser.add_argument("--jsonl-version", type=int, default=None, help="Expected header.version for --jsonl-tape")
    parser.add_argument("--jsonl-rules", type=str, default=None, help="Expected header.rules / rule_version for --jsonl-tape")
    parser.add_argument(
        "--ember-r7",
        action="store_true",
        help="Enforce R7 game replay contract (format='ember-basin-r7', rules='ember-basin-r7-v1', VisibleView.version=1; rejects R6 mixing)",
    )
    parser.add_argument("--jsonl-rule-manifest", type=Path, default=None, help="Optional JSON rule-version manifest binding --jsonl-tape")
    parser.add_argument("--receipt-log", type=Path, help="Receipt log (tape.jsonl, exchange.jsonl[.gz], or generic JSONL) to audit")
    parser.add_argument("--expected-view-version", type=int, default=None, help="Expected VisibleView.version in host exchange logs")
    parser.add_argument("--evidence-manifest", type=Path, help="JSON SHA-256 manifest of frozen R5/R6 baseline evidence files")
    parser.add_argument("--evidence-base-dir", type=Path, help="Base directory for relative paths in --evidence-manifest")
    parser.add_argument("--json-out", type=Path, help="Optional path to write structured JSON report")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if not any([
        args.trace_a,
        args.trace_b,
        args.simivo_archive,
        args.jsonl_tape,
        args.receipt_log,
        args.evidence_manifest,
    ]):
        parser.error(
            "Provide at least one target (--trace-a/--trace-b, --simivo-archive, "
            "--jsonl-tape, --receipt-log, or --evidence-manifest)"
        )

    allowed_rules: dict[int, set[str] | None] = {
        k: (None if v is None else set(v)) for k, v in DEFAULT_ALLOWED_SIMIVO_RULES.items()
    }
    for ver, rule in args.allow_rule:
        existing = allowed_rules.get(ver)
        if existing is None:
            allowed_rules[ver] = {rule}
        else:
            existing.add(rule)

    report = run_audit(
        trace_a=args.trace_a,
        trace_b=args.trace_b,
        trace_format=args.format,
        run_meta_a=args.run_meta_a,
        run_meta_b=args.run_meta_b,
        simivo_archive=args.simivo_archive,
        simivo_trace_csv=args.simivo_trace_csv,
        allowed_simivo_rules=allowed_rules,
        jsonl_tape=args.jsonl_tape,
        jsonl_summary=args.jsonl_summary,
        jsonl_expected_format=args.jsonl_format,
        jsonl_expected_version=args.jsonl_version,
        jsonl_expected_rules=args.jsonl_rules,
        ember_r7=args.ember_r7,
        jsonl_rule_manifest=args.jsonl_rule_manifest,
        receipt_log=args.receipt_log,
        expected_view_version=args.expected_view_version,
        evidence_manifest=args.evidence_manifest,
        evidence_base_dir=args.evidence_base_dir,
    )
    rendered = json.dumps(report, indent=2, sort_keys=False) + "\n"
    if args.json_out is not None:
        args.json_out.write_text(rendered, encoding="utf-8")
    sys.stdout.write(rendered)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
