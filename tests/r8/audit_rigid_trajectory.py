#!/usr/bin/env python3
"""Simivo R8 rigid-body trajectory & cross-arch determinism auditor.

Pure Python 3 standard library (3.11+). Usable both as a CLI tool (emitting structured JSON
and exiting non-zero on any failure) and as an importable Python module.

Supports:
  - CSV and JSONL (including .gz) rigid-body trajectory traces, both per-(step, body_id)
    and per-step aggregate formats (including nested JSONL pos/vel/bodies structures).
  - `--mode exact` (same-arch / snapshot-restore): ZERO tolerance on ALL columns including
    floating-point values and digests (with configurable `-0.0` vs `+0.0` handling, defaulting
    to canonical exact IEEE-754 float64 bit/value match).
  - `--mode cross-arch` (Mac arm64 vs NAS x86_64): ZERO tolerance on integer/bool/topology
    columns (`step`, `body_id`, `sleeping`, `contacts`, `event_count`, etc.) and configurable
    predefined tolerances on float columns (`pos <= 1e-6`, `rot <= 1e-6`, `vel <= 1e-5`,
    `ang_vel <= 1e-5`, `energy_rel <= 1e-4`), plus strict rejection of any NaN/Inf.
  - Exact first-divergence localization reporting `row_index`, `step`, `body_id`, `field`,
    `val_a`, `val_b`, `abs_diff`, `rel_diff`, `tolerance`, `raw_line_a`, `raw_line_b`.
  - `--start-step N` mid-run snapshot-restored suffix comparison (`N..T_end` vs `0..T_end`),
    enforcing non-empty overlap, exact start step N, exact matching end step, and zero
    missing/extra keys (never silently passing on truncated tail or length mismatch).
  - `--check-energy {elastic,damped}` energy conservation / bounded monotonic non-increase
    verification.
  - `--require-distinct-process` check rejecting identical file paths and same/missing PIDs.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
import gzip
import json
import math
from pathlib import Path
import re
import struct
import sys
from typing import Any, Mapping, Sequence

SCHEMA_VERSION = "r8-rigid-trajectory-audit/1"

# Exact 11-column CSV schema emitted by simivo-physics `PhysicsWorld::format_trace_rows()`
# (RIGID_BODY_API_VERSION = 1, PHYSICS_SNAPSHOT_VERSION = 1, strict tolerance = 0 cross-arch contract).
SIMIVO_PHYSICS_R8_CSV_COLUMNS: tuple[str, ...] = (
    "step",
    "body_id",
    "px",
    "py",
    "rot",
    "vx",
    "vy",
    "ang_vel",
    "sleeping",
    "contacts",
    "digest",
)

NAMED_SCHEMAS: dict[str, tuple[str, ...]] = {
    "simivo-physics-r8": SIMIVO_PHYSICS_R8_CSV_COLUMNS,
}

DEFAULT_TOL_POS = 1e-6
DEFAULT_TOL_ROT = 1e-6
DEFAULT_TOL_VEL = 1e-5
DEFAULT_TOL_ANG_VEL = 1e-5
DEFAULT_TOL_ENERGY_REL = 1e-4
DEFAULT_TOL_ENERGY_ABS = 1e-6
DEFAULT_TOL_DEFAULT_FLOAT = 1e-6

DEFAULT_ENERGY_DRIFT_REL = 1e-3
DEFAULT_ENERGY_INCREASE_REL = 1e-5
DEFAULT_ENERGY_ABS_EPS = 1e-6

ZERO_TOL_INT_FIELDS: frozenset[str] = frozenset({
    "step",
    "tick",
    "body_id",
    "id",
    "entity_id",
    "handle",
    "slot",
    "generation",
    "contacts",
    "contact_count",
    "event_count",
    "events",
    "body_count",
    "island_count",
    "collision_count",
    "active_bodies",
    "sleeping_bodies",
    "awake_bodies",
})

ZERO_TOL_BOOL_FIELDS: frozenset[str] = frozenset({
    "sleeping",
    "is_sleeping",
    "awake",
    "is_awake",
    "grounded",
    "colliding",
    "active",
    "ccd",
})

DIGEST_FIELDS: frozenset[str] = frozenset({
    "digest",
    "world_digest",
    "state_hash",
    "step_digest",
    "hash",
    "checksum",
})

POS_EXACT_FIELDS: frozenset[str] = frozenset({
    "x",
    "y",
    "z",
    "pos",
    "pos_x",
    "pos_y",
    "pos_z",
    "px",
    "py",
    "pz",
    "tx",
    "ty",
    "tz",
    "com_x",
    "com_y",
    "com_z",
    "position_x",
    "position_y",
    "position_z",
})

ROT_EXACT_FIELDS: frozenset[str] = frozenset({
    "rot",
    "angle",
    "theta",
    "yaw",
    "pitch",
    "roll",
    "rot_cos",
    "rot_sin",
    "cos",
    "sin",
    "qx",
    "qy",
    "qz",
    "qw",
    "rotation",
    "orientation",
})

VEL_EXACT_FIELDS: frozenset[str] = frozenset({
    "vx",
    "vy",
    "vz",
    "vel",
    "vel_x",
    "vel_y",
    "vel_z",
    "linvel",
    "linvel_x",
    "linvel_y",
    "linvel_z",
    "lin_vel",
    "lin_vel_x",
    "lin_vel_y",
    "lin_vel_z",
    "velocity_x",
    "velocity_y",
    "velocity_z",
    "speed",
})

ANG_VEL_EXACT_FIELDS: frozenset[str] = frozenset({
    "ang_vel",
    "angvel",
    "omega",
    "av",
    "wx",
    "wy",
    "wz",
    "ang_vel_x",
    "ang_vel_y",
    "ang_vel_z",
    "angvel_x",
    "angvel_y",
    "angvel_z",
    "angular_velocity",
    "angular_velocity_x",
    "angular_velocity_y",
    "angular_velocity_z",
})

ENERGY_EXACT_FIELDS: frozenset[str] = frozenset({
    "energy",
    "total_energy",
    "world_energy",
    "system_energy",
    "kinetic_energy",
    "potential_energy",
    "ke",
    "pe",
    "e_total",
    "e_kin",
    "e_pot",
    "body_energy",
})

STEP_LEVEL_ENERGY_FIELDS: frozenset[str] = frozenset({
    "total_energy",
    "world_energy",
    "system_energy",
    "e_total",
})

INT_STR_RE = re.compile(r"^[+-]?[0-9]+$")
NON_FINITE_TOKENS: frozenset[str] = frozenset({
    "nan",
    "+nan",
    "-nan",
    "inf",
    "+inf",
    "-inf",
    "infinity",
    "+infinity",
    "-infinity",
})


@dataclass
class Violation:
    rule: str
    severity: str
    message: str
    detail: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class Tolerances:
    pos: float = DEFAULT_TOL_POS
    rot: float = DEFAULT_TOL_ROT
    vel: float = DEFAULT_TOL_VEL
    ang_vel: float = DEFAULT_TOL_ANG_VEL
    energy_rel: float = DEFAULT_TOL_ENERGY_REL
    energy_abs: float = DEFAULT_TOL_ENERGY_ABS
    default_float: float = DEFAULT_TOL_DEFAULT_FLOAT
    column_overrides: dict[str, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": self.pos,
            "rot": self.rot,
            "vel": self.vel,
            "ang_vel": self.ang_vel,
            "energy_rel": self.energy_rel,
            "energy_abs": self.energy_abs,
            "default_float": self.default_float,
            "column_overrides": dict(self.column_overrides or {}),
        }


@dataclass
class TraceRecord:
    line: int
    raw_line: str
    step: int
    body_id: int | str | None
    fields: dict[str, Any]

    @property
    def key(self) -> tuple[int, int | str | None]:
        return (self.step, self.body_id)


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


def _detect_format(path: Path, raw: bytes) -> str:
    lower = path.name.lower()
    if lower.endswith((".csv", ".csv.gz")):
        return "csv"
    if lower.endswith((".jsonl", ".ndjson", ".jsonl.gz", ".ndjson.gz")):
        return "jsonl"
    first = next((ln.strip() for ln in raw.splitlines() if ln.strip()), b"")
    if first.startswith((b"{", b"[")):
        return "jsonl"
    return "csv"


def _field_base_name(field: str) -> str:
    """Normalize dotted/indexed JSON field names (e.g. 'pos.x' -> 'pos', 'vel[0]' -> 'vel')."""
    low = field.lower()
    if "." in low:
        head = low.split(".", 1)[0]
        tail = low.rsplit(".", 1)[-1]
        if head in ("pos", "position", "vel", "velocity", "linvel", "lin_vel", "rot", "rotation", "ang_vel", "angvel", "energy"):
            return head
        return tail
    if "[" in low:
        return low.split("[", 1)[0]
    return low


def classify_field(field: str) -> str:
    """Classify a trajectory column into its semantic comparison category."""
    low = field.lower()
    base = _field_base_name(low)

    if low in DIGEST_FIELDS or base in DIGEST_FIELDS or low.endswith("_digest") or low.endswith("_hash"):
        return "digest"
    if low in ZERO_TOL_INT_FIELDS or base in ZERO_TOL_INT_FIELDS or low.endswith("_count") or low.endswith("_id"):
        return "int"
    if low in ZERO_TOL_BOOL_FIELDS or base in ZERO_TOL_BOOL_FIELDS or low.startswith(("is_", "has_")):
        return "bool"

    if (
        low in ANG_VEL_EXACT_FIELDS
        or base in ANG_VEL_EXACT_FIELDS
        or low.startswith(("ang_vel_", "angvel_", "angular_velocity_"))
        or low.endswith(("_ang_vel", "_angvel"))
    ):
        return "ang_vel"
    if (
        low in VEL_EXACT_FIELDS
        or base in VEL_EXACT_FIELDS
        or low.startswith(("vel_", "linvel_", "lin_vel_", "velocity_"))
        or low.endswith(("_vel", "_linvel"))
    ):
        return "vel"
    if (
        low in POS_EXACT_FIELDS
        or base in POS_EXACT_FIELDS
        or low.startswith(("pos_", "position_", "com_"))
        or low.endswith(("_pos", "_position"))
    ):
        return "pos"
    if (
        low in ROT_EXACT_FIELDS
        or base in ROT_EXACT_FIELDS
        or low.startswith(("rot_", "quat_", "angle_", "rotation_"))
        or low.endswith(("_rot", "_angle"))
    ):
        return "rot"
    if (
        low in ENERGY_EXACT_FIELDS
        or base in ENERGY_EXACT_FIELDS
        or low.startswith("energy_")
        or low.endswith("_energy")
    ):
        return "energy"
    return "other"


def _float64_bits(val: float, *, canonicalize_neg_zero: bool) -> bytes:
    if canonicalize_neg_zero and val == 0.0:
        val = 0.0
    return struct.pack(">d", val)


def _is_neg_zero(val: float) -> bool:
    return val == 0.0 and math.copysign(1.0, val) < 0.0


def _flatten_json_fields(obj: Mapping[str, Any], prefix: str = "") -> dict[str, Any]:
    """Flatten nested JSON dicts/numeric lists into deterministic scalar field names."""
    out: dict[str, Any] = {}
    for key, val in obj.items():
        full = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(val, dict):
            out.update(_flatten_json_fields(val, full))
        elif isinstance(val, list):
            if val and all(not isinstance(item, (dict, list)) for item in val):
                for idx, item in enumerate(val):
                    out[f"{full}[{idx}]"] = item
            else:
                out[full] = val
        else:
            out[full] = val
    return out


def _parse_bool_str(text: str) -> bool | None:
    low = text.strip().lower()
    if low in ("true", "t", "yes"):
        return True
    if low in ("false", "f", "no"):
        return False
    if low == "1":
        return True
    if low == "0":
        return False
    return None


def _parse_csv_value(field: str, raw_text: str, category: str) -> tuple[Any, str | None]:
    """Parse a CSV string cell according to field category.

    Returns (parsed_value, error_reason_or_None).
    """
    s = raw_text.strip()
    if category == "digest":
        return s, None

    if s.lower() in NON_FINITE_TOKENS:
        return s, "non_finite_value"

    if category == "bool":
        parsed = _parse_bool_str(s)
        if parsed is None:
            return s, "invalid_bool_value"
        return parsed, None

    if category == "int":
        if INT_STR_RE.match(s):
            return int(s), None
        # Allow string body_id like "box_1" for body_id / id / handle.
        if field.lower() in ("body_id", "id", "entity_id", "handle"):
            return s, None
        return s, "invalid_int_value"

    if category in ("pos", "rot", "vel", "ang_vel", "energy"):
        try:
            fval = float(s)
        except ValueError:
            return s, "invalid_float_value"
        if not math.isfinite(fval):
            return fval, "non_finite_value"
        return fval, None

    # category == "other": infer bool -> int -> float -> string.
    low = s.lower()
    if low in ("true", "false"):
        return (low == "true"), None
    if INT_STR_RE.match(s):
        return int(s), None
    try:
        fval = float(s)
    except ValueError:
        return s, None
    if not math.isfinite(fval):
        return fval, "non_finite_value"
    return fval, None


def _check_json_value_finite(field: str, val: Any) -> str | None:
    if type(val) is float:
        if not math.isfinite(val):
            return "non_finite_value"
    elif isinstance(val, str):
        cat = classify_field(field)
        if cat != "digest" and val.strip().lower() in NON_FINITE_TOKENS:
            return "non_finite_value"
    elif isinstance(val, list):
        for item in val:
            err = _check_json_value_finite(field, item)
            if err:
                return err
    return None


def _extract_step_and_body(
    fields: Mapping[str, Any],
    *,
    has_body_column: bool,
) -> tuple[int | None, int | str | None, str | None]:
    raw_step = fields.get("step")
    if raw_step is None:
        raw_step = fields.get("tick")
    if raw_step is None:
        return None, None, "missing_step"
    if type(raw_step) is bool:
        return None, None, "invalid_step"
    if type(raw_step) is int:
        step = raw_step
    elif isinstance(raw_step, str) and INT_STR_RE.match(raw_step.strip()):
        step = int(raw_step.strip())
    else:
        return None, None, "invalid_step"

    body_id: int | str | None = None
    if has_body_column:
        for cand in ("body_id", "entity_id", "id", "handle"):
            if cand in fields:
                raw_bid = fields[cand]
                if type(raw_bid) is bool or raw_bid is None:
                    return step, None, "invalid_body_id"
                if type(raw_bid) is int:
                    body_id = raw_bid
                elif isinstance(raw_bid, str):
                    bs = raw_bid.strip()
                    body_id = int(bs) if INT_STR_RE.match(bs) else bs
                else:
                    return step, None, "invalid_body_id"
                break
    return step, body_id, None


def _parse_csv_trace(
    raw: bytes,
    label: str,
) -> tuple[list[str], list[TraceRecord], dict[str, Any], list[Violation]]:
    violations: list[Violation] = []
    meta: dict[str, Any] = {}

    if not raw.strip():
        violations.append(Violation("empty_trace", "error", f"CSV trace '{label}' is empty", {"trace": label}))
        return [], [], meta, violations

    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        violations.append(Violation("invalid_utf8", "error", f"CSV trace '{label}' is not valid UTF-8: {exc}", {"trace": label}))
        return [], [], meta, violations

    raw_lines = text.splitlines()
    if not raw_lines:
        violations.append(Violation("empty_trace", "error", f"CSV trace '{label}' has no lines", {"trace": label}))
        return [], [], meta, violations

    header = [h.strip() for h in next(csv.reader([raw_lines[0]]))]
    if not header or any(not h for h in header):
        violations.append(Violation("malformed_csv_header", "error", f"Invalid CSV header in '{label}'", {"trace": label, "header": header}))
        return header, [], meta, violations
    if len(set(header)) != len(header):
        violations.append(Violation("duplicate_csv_column", "error", f"Duplicate column name in CSV header of '{label}'", {"trace": label, "header": header}))
        return header, [], meta, violations

    categories = {col: classify_field(col) for col in header}
    has_body_col = any(c.lower() in ("body_id", "entity_id", "id", "handle") for c in header)
    records: list[TraceRecord] = []

    for lineno, raw_line in enumerate(raw_lines[1:], start=2):
        if not raw_line.strip():
            violations.append(Violation("malformed_csv_row", "error", f"Blank line in CSV trace '{label}' at line {lineno}", {"trace": label, "line": lineno}))
            continue
        parsed_cells = next(csv.reader([raw_line]))
        if len(parsed_cells) != len(header):
            violations.append(Violation(
                "malformed_csv_row",
                "error",
                f"Column count mismatch in CSV trace '{label}' line {lineno}: expected {len(header)}, got {len(parsed_cells)}",
                {"trace": label, "line": lineno, "expected": len(header), "actual": len(parsed_cells)},
            ))
            continue

        row_fields: dict[str, Any] = {}
        row_non_finite_events: list[tuple[str, str]] = []
        row_parse_errors: list[tuple[str, str, str]] = []
        for col, cell in zip(header, parsed_cells):
            val, err = _parse_csv_value(col, cell, categories[col])
            row_fields[col] = val
            if err == "non_finite_value":
                row_non_finite_events.append((col, cell.strip()))
            elif err is not None:
                row_parse_errors.append((err, col, cell.strip()))

        step, body_id, key_err = _extract_step_and_body(row_fields, has_body_column=has_body_col)
        for col, raw_cell in row_non_finite_events:
            violations.append(Violation(
                "non_finite_value",
                "error",
                f"Non-finite value '{raw_cell}' in '{label}' line {lineno} column '{col}'",
                {
                    "trace": label,
                    "line": lineno,
                    "step": step,
                    "body_id": body_id,
                    "field": col,
                    "value": raw_cell,
                    "raw_line": raw_line,
                },
            ))
        for err, col, raw_cell in row_parse_errors:
            violations.append(Violation(
                err,
                "error",
                f"Invalid value '{raw_cell}' for column '{col}' ({err}) in '{label}' line {lineno}",
                {
                    "trace": label,
                    "line": lineno,
                    "step": step,
                    "body_id": body_id,
                    "field": col,
                    "value": raw_cell,
                    "raw_line": raw_line,
                },
            ))
        if key_err is not None or step is None:
            violations.append(Violation(
                key_err or "missing_step",
                "error",
                f"Missing or invalid step/body_id in '{label}' line {lineno}",
                {"trace": label, "line": lineno, "raw_line": raw_line},
            ))
            continue

        records.append(TraceRecord(line=lineno, raw_line=raw_line, step=step, body_id=body_id, fields=row_fields))

    if not records and not any(v.rule == "empty_trace" for v in violations):
        violations.append(Violation("empty_trace", "error", f"CSV trace '{label}' contains 0 data rows", {"trace": label, "header": header}))

    return header, records, meta, violations


def _is_jsonl_meta_header(obj: Any) -> bool:
    if not isinstance(obj, dict):
        return False
    has_step = "step" in obj or "tick" in obj
    if has_step:
        return False
    return bool({"meta", "pid", "format", "scenario", "arch", "seed"} & set(obj.keys()))


def _parse_jsonl_trace(
    raw: bytes,
    label: str,
) -> tuple[list[str], list[TraceRecord], dict[str, Any], list[Violation]]:
    violations: list[Violation] = []
    meta: dict[str, Any] = {}
    records: list[TraceRecord] = []
    field_order: list[str] = []
    seen_fields: set[str] = set()

    if not raw.strip():
        violations.append(Violation("empty_trace", "error", f"JSONL trace '{label}' is empty", {"trace": label}))
        return [], [], meta, violations

    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as exc:
        violations.append(Violation("invalid_utf8", "error", f"JSONL trace '{label}' is not valid UTF-8: {exc}", {"trace": label}))
        return [], [], meta, violations

    for lineno, raw_line in enumerate(text.splitlines(), start=1):
        if not raw_line.strip():
            violations.append(Violation("malformed_jsonl_line", "error", f"Blank line in JSONL trace '{label}' at line {lineno}", {"trace": label, "line": lineno}))
            continue
        try:
            obj = _loads_strict(raw_line)
        except (json.JSONDecodeError, ValueError) as exc:
            violations.append(Violation("malformed_jsonl_line", "error", f"Invalid JSON in '{label}' line {lineno}: {exc}", {"trace": label, "line": lineno}))
            continue

        if not isinstance(obj, dict):
            violations.append(Violation("malformed_jsonl_line", "error", f"Expected JSON object in '{label}' line {lineno}", {"trace": label, "line": lineno}))
            continue

        if lineno == 1 and _is_jsonl_meta_header(obj):
            meta = dict(obj.get("meta", obj)) if isinstance(obj.get("meta"), dict) else dict(obj)
            continue

        # Support nested per-step {"step": ..., "bodies": [{...}, ...]} as well as flat rows.
        if "bodies" in obj and isinstance(obj["bodies"], list):
            parent_step = obj.get("step", obj.get("tick"))
            step_level = {k: v for k, v in obj.items() if k != "bodies"}
            flat_parent = _flatten_json_fields(step_level)
            for k, v in flat_parent.items():
                if _check_json_value_finite(k, v) == "non_finite_value":
                    violations.append(Violation(
                        "non_finite_value",
                        "error",
                        f"Non-finite value in '{label}' line {lineno} field '{k}'",
                        {"trace": label, "line": lineno, "field": k, "value": str(v), "raw_line": raw_line},
                    ))
            if not obj["bodies"]:
                step, body_id, key_err = _extract_step_and_body(flat_parent, has_body_column=False)
                if key_err or step is None:
                    violations.append(Violation(key_err or "missing_step", "error", f"Invalid step in '{label}' line {lineno}", {"trace": label, "line": lineno}))
                else:
                    for k in flat_parent:
                        if k not in seen_fields:
                            seen_fields.add(k)
                            field_order.append(k)
                    records.append(TraceRecord(line=lineno, raw_line=raw_line, step=step, body_id=body_id, fields=flat_parent))
                continue

            for body_idx, body_obj in enumerate(obj["bodies"]):
                if not isinstance(body_obj, dict):
                    violations.append(Violation("malformed_jsonl_line", "error", f"Non-object body at index {body_idx} in '{label}' line {lineno}", {"trace": label, "line": lineno}))
                    continue
                merged = dict(flat_parent)
                if parent_step is not None and "step" not in merged:
                    merged["step"] = parent_step
                flat_body = _flatten_json_fields(body_obj)
                merged.update(flat_body)
                for k, v in flat_body.items():
                    if _check_json_value_finite(k, v) == "non_finite_value":
                        violations.append(Violation(
                            "non_finite_value",
                            "error",
                            f"Non-finite value in '{label}' line {lineno} field '{k}'",
                            {"trace": label, "line": lineno, "field": k, "value": str(v), "raw_line": raw_line},
                        ))
                has_bid = any(c in merged for c in ("body_id", "entity_id", "id", "handle"))
                step, body_id, key_err = _extract_step_and_body(merged, has_body_column=has_bid)
                if key_err or step is None:
                    violations.append(Violation(key_err or "missing_step", "error", f"Invalid step/body_id in '{label}' line {lineno}", {"trace": label, "line": lineno}))
                    continue
                if body_id is None:
                    body_id = body_idx
                    merged["body_id"] = body_idx
                for k in merged:
                    if k not in seen_fields:
                        seen_fields.add(k)
                        field_order.append(k)
                records.append(TraceRecord(line=lineno, raw_line=raw_line, step=step, body_id=body_id, fields=merged))
            continue

        flat = _flatten_json_fields(obj)
        has_bid = any(c in flat for c in ("body_id", "entity_id", "id", "handle"))
        step, body_id, key_err = _extract_step_and_body(flat, has_body_column=has_bid)
        for k, v in flat.items():
            if _check_json_value_finite(k, v) == "non_finite_value":
                violations.append(Violation(
                    "non_finite_value",
                    "error",
                    f"Non-finite value in '{label}' line {lineno} field '{k}'",
                    {
                        "trace": label,
                        "line": lineno,
                        "step": step,
                        "body_id": body_id,
                        "field": k,
                        "value": str(v),
                        "raw_line": raw_line,
                    },
                ))
        if key_err or step is None:
            violations.append(Violation(key_err or "missing_step", "error", f"Missing or invalid step/body_id in '{label}' line {lineno}", {"trace": label, "line": lineno, "raw_line": raw_line}))
            continue
        for k in flat:
            if k not in seen_fields:
                seen_fields.add(k)
                field_order.append(k)
        records.append(TraceRecord(line=lineno, raw_line=raw_line, step=step, body_id=body_id, fields=flat))

    if not records and not any(v.rule == "empty_trace" for v in violations):
        violations.append(Violation("empty_trace", "error", f"JSONL trace '{label}' contains 0 frame rows", {"trace": label}))

    return field_order, records, meta, violations


def _validate_trace_ordering(records: Sequence[TraceRecord], label: str) -> list[Violation]:
    violations: list[Violation] = []
    seen_keys: set[tuple[int, int | str | None]] = set()
    prev_step: int | None = None
    for rec in records:
        if prev_step is not None and rec.step < prev_step:
            violations.append(Violation(
                "non_monotonic_step",
                "error",
                f"Step decreased from {prev_step} to {rec.step} in '{label}' line {rec.line}",
                {"trace": label, "line": rec.line, "prev_step": prev_step, "step": rec.step},
            ))
            break
        prev_step = rec.step
        if rec.key in seen_keys:
            violations.append(Violation(
                "duplicate_key",
                "error",
                f"Duplicate (step={rec.step}, body_id={rec.body_id!r}) in '{label}' line {rec.line}",
                {"trace": label, "line": rec.line, "step": rec.step, "body_id": rec.body_id},
            ))
            break
        seen_keys.add(rec.key)
    return violations


def _is_numeric_scalar(val: Any) -> bool:
    return isinstance(val, (int, float)) and type(val) is not bool


def _compare_scalar_field(
    field: str,
    val_a: Any,
    val_b: Any,
    *,
    mode: str,
    tolerances: Tolerances,
    strict_signed_zero: bool,
    has_kinematic_floats: bool,
    strict_digest: bool,
) -> tuple[bool, dict[str, Any] | None]:
    """Compare a single field value from A and B.

    Returns (passed, diff_info_or_None). If passed is True, diff_info may still carry
    informational digest mismatch details when `info_only=True`.
    """
    cat = classify_field(field)

    # Check non-finite floats defensively even if parser already reported them.
    for side, val in (("a", val_a), ("b", val_b)):
        if type(val) is float and not math.isfinite(val):
            return False, {
                "reason": "non_finite_value",
                "abs_diff": None,
                "rel_diff": None,
                "tolerance": 0.0,
                "side": side,
            }
        if isinstance(val, str) and cat != "digest" and val.strip().lower() in NON_FINITE_TOKENS:
            return False, {
                "reason": "non_finite_value",
                "abs_diff": None,
                "rel_diff": None,
                "tolerance": 0.0,
                "side": side,
            }

    # Handle digest fields.
    if cat == "digest":
        if str(val_a) == str(val_b):
            return True, None
        if mode == "cross-arch" and has_kinematic_floats and not strict_digest:
            return True, {"info_only": True, "reason": "cross_arch_digest_diff"}
        return False, {
            "reason": "digest_mismatch",
            "abs_diff": None,
            "rel_diff": None,
            "tolerance": 0.0,
        }

    # Strict boolean type check (never allow True == 1).
    if cat == "bool" or type(val_a) is bool or type(val_b) is bool:
        if type(val_a) is bool and type(val_b) is bool and val_a == val_b:
            return True, None
        return False, {
            "reason": "zero_tolerance_field_mismatch",
            "abs_diff": None,
            "rel_diff": None,
            "tolerance": 0.0,
        }

    # Strict integer / topology columns: ZERO tolerance in BOTH exact and cross-arch modes.
    if cat == "int":
        if type(val_a) is int and type(val_b) is int:
            if val_a == val_b:
                return True, None
            diff = abs(val_a - val_b)
            denom = max(abs(val_a), abs(val_b))
            return False, {
                "reason": "zero_tolerance_field_mismatch",
                "abs_diff": diff,
                "rel_diff": (diff / denom) if denom else None,
                "tolerance": 0,
            }
        if val_a == val_b and type(val_a) is type(val_b):
            return True, None
        return False, {
            "reason": "zero_tolerance_field_mismatch",
            "abs_diff": None,
            "rel_diff": None,
            "tolerance": 0,
        }

    # Both numeric scalars.
    if _is_numeric_scalar(val_a) and _is_numeric_scalar(val_b):
        is_float_col = cat in ("pos", "rot", "vel", "ang_vel", "energy") or type(val_a) is float or type(val_b) is float
        if not is_float_col:
            # Both plain integers in an "other" column -> zero tolerance.
            if val_a == val_b:
                return True, None
            diff = abs(val_a - val_b)
            denom = max(abs(val_a), abs(val_b))
            return False, {
                "reason": "zero_tolerance_field_mismatch",
                "abs_diff": diff,
                "rel_diff": (diff / denom) if denom else None,
                "tolerance": 0,
            }

        fa = float(val_a)
        fb = float(val_b)
        abs_diff = abs(fa - fb)
        denom = max(abs(fa), abs(fb))
        rel_diff = (abs_diff / denom) if denom > 0.0 else 0.0

        if mode == "exact":
            if strict_signed_zero and fa == 0.0 and fb == 0.0 and _is_neg_zero(fa) != _is_neg_zero(fb):
                return False, {
                    "reason": "signed_zero_mismatch",
                    "abs_diff": 0.0,
                    "rel_diff": 0.0,
                    "tolerance": 0.0,
                }
            bits_a = _float64_bits(fa, canonicalize_neg_zero=not strict_signed_zero)
            bits_b = _float64_bits(fb, canonicalize_neg_zero=not strict_signed_zero)
            if bits_a == bits_b:
                return True, None
            return False, {
                "reason": "exact_float_mismatch",
                "abs_diff": abs_diff,
                "rel_diff": rel_diff,
                "tolerance": 0.0,
            }

        # mode == "cross-arch"
        overrides = tolerances.column_overrides or {}
        if field in overrides:
            tol = overrides[field]
            if abs_diff <= tol:
                return True, None
            return False, {
                "reason": "cross_arch_float_tolerance_exceeded",
                "abs_diff": abs_diff,
                "rel_diff": rel_diff,
                "tolerance": tol,
            }

        if cat == "energy":
            limit = max(tolerances.energy_rel * denom, tolerances.energy_abs)
            if abs_diff <= limit:
                return True, None
            return False, {
                "reason": "cross_arch_energy_tolerance_exceeded",
                "abs_diff": abs_diff,
                "rel_diff": rel_diff,
                "tolerance": {"energy_rel": tolerances.energy_rel, "energy_abs": tolerances.energy_abs, "effective_abs": limit},
            }

        tol_map = {
            "pos": tolerances.pos,
            "rot": tolerances.rot,
            "vel": tolerances.vel,
            "ang_vel": tolerances.ang_vel,
        }
        tol = tol_map.get(cat, tolerances.default_float)
        if abs_diff <= tol:
            return True, None
        return False, {
            "reason": "cross_arch_float_tolerance_exceeded",
            "abs_diff": abs_diff,
            "rel_diff": rel_diff,
            "tolerance": tol,
        }

    # Fallback: strings, lists, or mismatched types -> exact equality required.
    if type(val_a) is type(val_b) and val_a == val_b:
        return True, None
    return False, {
        "reason": "zero_tolerance_field_mismatch",
        "abs_diff": None,
        "rel_diff": None,
        "tolerance": 0,
    }


def _select_energy_field(fields: Sequence[str], explicit_field: str | None) -> str | None:
    if explicit_field is not None:
        return explicit_field if explicit_field in fields else None
    priority = (
        "total_energy",
        "world_energy",
        "system_energy",
        "e_total",
        "energy",
        "kinetic_energy",
        "ke",
        "body_energy",
    )
    lower_map = {f.lower(): f for f in fields}
    for cand in priority:
        if cand in lower_map:
            return lower_map[cand]
    for f in fields:
        if classify_field(f) == "energy":
            return f
    return None


def _check_energy_trace(
    records: Sequence[TraceRecord],
    *,
    trace_label: str,
    energy_mode: str,
    energy_field: str | None,
    energy_aggregation: str,
    energy_drift_rel: float,
    energy_increase_rel: float,
    energy_abs_eps: float,
) -> tuple[dict[str, Any], list[Violation]]:
    violations: list[Violation] = []
    if not records:
        return {"ok": False, "steps_checked": 0}, violations

    all_fields = list(records[0].fields.keys())
    col = _select_energy_field(all_fields, energy_field)
    if col is None:
        violations.append(Violation(
            "energy_field_missing",
            "error",
            f"Energy check ({energy_mode}) requested, but no energy column found in '{trace_label}'",
            {"trace": trace_label, "requested_field": energy_field, "available_fields": all_fields},
        ))
        return {"ok": False, "field": energy_field, "steps_checked": 0}, violations

    agg = energy_aggregation
    if agg == "auto":
        agg = "step" if col.lower() in STEP_LEVEL_ENERGY_FIELDS else "sum"

    # Group records by step in trace order.
    step_series: list[tuple[int, float]] = []
    by_step: dict[int, list[float]] = {}
    step_order: list[int] = []
    for rec in records:
        val = rec.fields.get(col)
        if not _is_numeric_scalar(val) or not math.isfinite(float(val)):
            violations.append(Violation(
                "energy_non_finite",
                "error",
                f"Non-numeric or non-finite energy in '{trace_label}' step {rec.step} line {rec.line}",
                {"trace": trace_label, "step": rec.step, "line": rec.line, "field": col, "value": str(val)},
            ))
            return {"ok": False, "field": col, "steps_checked": len(step_order)}, violations
        if rec.step not in by_step:
            by_step[rec.step] = []
            step_order.append(rec.step)
        by_step[rec.step].append(float(val))

    for step in step_order:
        vals = by_step[step]
        if agg == "step":
            # Verify all rows in this step agree on the system-level energy.
            first = vals[0]
            if any(abs(v - first) > 1e-12 for v in vals[1:]):
                violations.append(Violation(
                    "energy_step_inconsistent",
                    "error",
                    f"Inconsistent step-level energy '{col}' across bodies at step {step} in '{trace_label}'",
                    {"trace": trace_label, "step": step, "field": col, "values": vals[:8]},
                ))
                return {"ok": False, "field": col, "steps_checked": len(step_series)}, violations
            step_series.append((step, first))
        else:
            step_series.append((step, math.fsum(vals)))

    e0_step, e0 = step_series[0]
    max_drift_abs = 0.0
    max_drift_rel = 0.0
    max_step_increase = 0.0
    first_energy_violation: dict[str, Any] | None = None

    prev_step, prev_e = e0_step, e0
    for step, energy in step_series[1:]:
        drift_abs = abs(energy - e0)
        denom0 = max(abs(e0), 1e-12)
        drift_rel = drift_abs / denom0
        max_drift_abs = max(max_drift_abs, drift_abs)
        max_drift_rel = max(max_drift_rel, drift_rel)
        delta_step = energy - prev_e
        if delta_step > max_step_increase:
            max_step_increase = delta_step

        if energy_mode == "elastic":
            limit = max(energy_drift_rel * abs(e0), energy_abs_eps)
            if drift_abs > limit and first_energy_violation is None:
                first_energy_violation = {
                    "trace": trace_label,
                    "mode": "elastic",
                    "field": col,
                    "step": step,
                    "initial_step": e0_step,
                    "energy": energy,
                    "initial_energy": e0,
                    "drift_abs": drift_abs,
                    "drift_rel": drift_rel,
                    "limit_abs": limit,
                    "limit_rel": energy_drift_rel,
                }
                violations.append(Violation(
                    "energy_conservation_breach",
                    "error",
                    (
                        f"Elastic energy drift exceeded at step {step} in '{trace_label}': "
                        f"|{energy} - {e0}| = {drift_abs:.3e} (rel {drift_rel:.3e} > {energy_drift_rel:.3e})"
                    ),
                    first_energy_violation,
                ))
        elif energy_mode == "damped":
            step_limit = max(energy_increase_rel * max(abs(prev_e), abs(e0)), energy_abs_eps)
            initial_limit = max(energy_increase_rel * abs(e0), energy_abs_eps)
            if (delta_step > step_limit or (energy - e0) > initial_limit) and first_energy_violation is None:
                first_energy_violation = {
                    "trace": trace_label,
                    "mode": "damped",
                    "field": col,
                    "step": step,
                    "prev_step": prev_step,
                    "energy": energy,
                    "prev_energy": prev_e,
                    "initial_energy": e0,
                    "step_increase": delta_step,
                    "net_increase_from_initial": energy - e0,
                    "limit_abs": step_limit,
                    "limit_rel": energy_increase_rel,
                }
                violations.append(Violation(
                    "energy_damped_increase",
                    "error",
                    (
                        f"Damped/restitution=0 run gained energy at step {step} in '{trace_label}': "
                        f"{prev_e} -> {energy} (delta +{delta_step:.3e} > {step_limit:.3e})"
                    ),
                    first_energy_violation,
                ))
        prev_step, prev_e = step, energy

    return {
        "ok": first_energy_violation is None,
        "mode": energy_mode,
        "field": col,
        "aggregation": agg,
        "steps_checked": len(step_series),
        "initial_step": e0_step,
        "initial_energy": e0,
        "final_step": step_series[-1][0],
        "final_energy": step_series[-1][1],
        "max_drift_abs": max_drift_abs,
        "max_drift_rel": max_drift_rel,
        "max_step_increase": max_step_increase,
        "first_violation": first_energy_violation,
    }, violations


def _read_pid_from_meta_file(path: Path) -> tuple[int | None, str | None]:
    try:
        data = _loads_strict(path.read_bytes())
    except (OSError, ValueError) as exc:
        return None, f"Failed reading metadata file {path}: {exc}"
    if not isinstance(data, dict):
        return None, f"Metadata file {path} must contain a JSON object"
    pid = data.get("pid")
    if type(pid) is not int or pid <= 0:
        return None, f"Metadata file {path} missing valid positive integer 'pid'"
    return pid, None


def compare_rigid_trajectories(
    path_a: Path,
    path_b: Path,
    *,
    mode: str = "exact",
    fmt: str = "auto",
    expect_schema: str | None = None,
    start_step: int | None = None,
    tolerances: Tolerances | None = None,
    strict_signed_zero: bool = False,
    strict_digest: bool = False,
    check_energy: str | None = None,
    energy_field: str | None = None,
    energy_aggregation: str = "auto",
    energy_drift_rel: float = DEFAULT_ENERGY_DRIFT_REL,
    energy_increase_rel: float = DEFAULT_ENERGY_INCREASE_REL,
    energy_abs_eps: float = DEFAULT_ENERGY_ABS_EPS,
    meta_a: Path | None = None,
    meta_b: Path | None = None,
    require_distinct_process: bool = False,
    allow_same_file: bool = False,
) -> dict[str, Any]:
    """Compare two rigid-body trajectory traces and return a structured audit report."""
    if mode not in ("exact", "cross-arch"):
        raise ValueError(f"Unsupported mode: {mode!r} (expected 'exact' or 'cross-arch')")
    if check_energy is not None and check_energy not in ("elastic", "damped"):
        raise ValueError(f"Unsupported check_energy mode: {check_energy!r} (expected 'elastic' or 'damped')")
    if expect_schema is not None and expect_schema not in NAMED_SCHEMAS:
        raise ValueError(f"Unsupported expect_schema: {expect_schema!r} (expected one of {sorted(NAMED_SCHEMAS)})")

    tol = tolerances or Tolerances()
    violations: list[Violation] = []
    first_divergence: dict[str, Any] | None = None

    def make_report(
        *,
        resolved_fmt: str = fmt,
        rows_a_total: int = 0,
        rows_b_total: int = 0,
        rows_compared: int = 0,
        step_range_a: list[int] | None = None,
        step_range_b: list[int] | None = None,
        process_info: dict[str, Any] | None = None,
        energy_report: dict[str, Any] | None = None,
        digest_mismatches: int = 0,
        max_diffs: dict[str, float] | None = None,
    ) -> dict[str, Any]:
        return {
            "schema_version": SCHEMA_VERSION,
            "ok": len(violations) == 0,
            "mode": mode,
            "format": resolved_fmt,
            "trace_a": str(path_a),
            "trace_b": str(path_b),
            "start_step": start_step,
            "strict_signed_zero": strict_signed_zero,
            "tolerances": tol.to_dict() if mode == "cross-arch" else {"all_columns": 0.0},
            "rows_a_total": rows_a_total,
            "rows_b_total": rows_b_total,
            "rows_compared": rows_compared,
            "step_range_a": step_range_a,
            "step_range_b": step_range_b,
            "process_check": process_info,
            "energy_check": energy_report,
            "digest_mismatches_info": digest_mismatches,
            "max_float_abs_diffs": max_diffs or {},
            "first_divergence": first_divergence,
            "violations": [v.to_dict() for v in violations],
        }

    if not path_a.is_file():
        violations.append(Violation("missing_trace", "error", f"Trace A not found: {path_a}", {"path": str(path_a)}))
    if not path_b.is_file():
        violations.append(Violation("missing_trace", "error", f"Trace B not found: {path_b}", {"path": str(path_b)}))
    if violations:
        return make_report()

    if (require_distinct_process or not allow_same_file) and path_a.resolve() == path_b.resolve():
        violations.append(Violation(
            "same_trace_file",
            "error",
            f"Trace A and Trace B resolve to the identical file: {path_a.resolve()}",
            {"path_a": str(path_a), "path_b": str(path_b)},
        ))

    raw_a = _open_maybe_gzip_bytes(path_a)
    raw_b = _open_maybe_gzip_bytes(path_b)
    fmt_a = _detect_format(path_a, raw_a) if fmt == "auto" else fmt
    fmt_b = _detect_format(path_b, raw_b) if fmt == "auto" else fmt
    if fmt_a != fmt_b:
        violations.append(Violation(
            "format_mismatch",
            "error",
            f"Trace format mismatch: A is {fmt_a}, B is {fmt_b}",
            {"format_a": fmt_a, "format_b": fmt_b},
        ))

    if fmt_a == "csv":
        fields_a, recs_a, inline_meta_a, viol_a = _parse_csv_trace(raw_a, str(path_a))
    else:
        fields_a, recs_a, inline_meta_a, viol_a = _parse_jsonl_trace(raw_a, str(path_a))

    if fmt_b == "csv":
        fields_b, recs_b, inline_meta_b, viol_b = _parse_csv_trace(raw_b, str(path_b))
    else:
        fields_b, recs_b, inline_meta_b, viol_b = _parse_jsonl_trace(raw_b, str(path_b))

    violations.extend(viol_a)
    violations.extend(viol_b)

    # Process distinctness check (from --meta-a/--meta-b or inline JSONL metadata header).
    process_info: dict[str, Any] | None = None
    if require_distinct_process or meta_a is not None or meta_b is not None:
        pid_a: int | None = None
        pid_b: int | None = None
        if meta_a is not None or meta_b is not None:
            if meta_a is None or meta_b is None:
                violations.append(Violation(
                    "incomplete_process_metadata",
                    "error",
                    "Both --meta-a and --meta-b must be provided together",
                    {},
                ))
            else:
                pid_a, err_a = _read_pid_from_meta_file(meta_a)
                pid_b, err_b = _read_pid_from_meta_file(meta_b)
                if err_a:
                    violations.append(Violation("invalid_process_metadata", "error", err_a, {"side": "a"}))
                if err_b:
                    violations.append(Violation("invalid_process_metadata", "error", err_b, {"side": "b"}))
        else:
            raw_pid_a = inline_meta_a.get("pid")
            raw_pid_b = inline_meta_b.get("pid")
            pid_a = raw_pid_a if type(raw_pid_a) is int and raw_pid_a > 0 else None
            pid_b = raw_pid_b if type(raw_pid_b) is int and raw_pid_b > 0 else None

        process_info = {
            "required": require_distinct_process,
            "pid_a": pid_a,
            "pid_b": pid_b,
            "distinct_paths": path_a.resolve() != path_b.resolve(),
        }
        if pid_a is None or pid_b is None:
            if not any(v.rule in ("invalid_process_metadata", "incomplete_process_metadata") for v in violations):
                violations.append(Violation(
                    "missing_process_pid",
                    "error",
                    "Distinct process check requires positive integer 'pid' for both runs (via --meta-a/--meta-b or JSONL header)",
                    process_info,
                ))
        elif pid_a == pid_b:
            violations.append(Violation(
                "same_process_pid",
                "error",
                f"Both runs share identical PID {pid_a}; independent processes are required",
                process_info,
            ))

    # Ordering & uniqueness checks on raw parsed traces.
    violations.extend(_validate_trace_ordering(recs_a, str(path_a)))
    violations.extend(_validate_trace_ordering(recs_b, str(path_b)))

    step_range_a = [recs_a[0].step, recs_a[-1].step] if recs_a else None
    step_range_b = [recs_b[0].step, recs_b[-1].step] if recs_b else None

    # Check optional named contract schema (e.g. `simivo-physics-r8` 11-column header contract).
    if expect_schema is not None:
        expected_cols = list(NAMED_SCHEMAS[expect_schema])
        for side_label, actual_cols in (("a", fields_a), ("b", fields_b)):
            if actual_cols != expected_cols:
                violations.append(Violation(
                    "expected_schema_mismatch",
                    "error",
                    f"Trace {side_label.upper()} header does not match '{expect_schema}' schema: expected {expected_cols}, got {actual_cols}",
                    {"schema": expect_schema, "side": side_label, "expected": expected_cols, "actual": actual_cols},
                ))
                if first_divergence is None:
                    first_divergence = {
                        "row_index": None,
                        "step": None,
                        "body_id": None,
                        "field": "header",
                        "val_a": fields_a,
                        "val_b": fields_b,
                        "abs_diff": None,
                        "rel_diff": None,
                        "tolerance": 0,
                        "raw_line_a": None,
                        "raw_line_b": None,
                        "reason": "expected_schema_mismatch",
                    }

    # Check schema compatibility.
    set_a = set(fields_a)
    set_b = set(fields_b)
    if fields_a and fields_b and set_a != set_b:
        missing_in_b = sorted(set_a - set_b)
        extra_in_b = sorted(set_b - set_a)
        violations.append(Violation(
            "schema_mismatch",
            "error",
            f"Trace columns differ: missing_in_b={missing_in_b}, extra_in_b={extra_in_b}",
            {"missing_in_b": missing_in_b, "extra_in_b": extra_in_b},
        ))
        if first_divergence is None:
            first_divergence = {
                "row_index": None,
                "step": None,
                "body_id": None,
                "field": missing_in_b[0] if missing_in_b else extra_in_b[0],
                "val_a": fields_a,
                "val_b": fields_b,
                "abs_diff": None,
                "rel_diff": None,
                "tolerance": 0,
                "raw_line_a": None,
                "raw_line_b": None,
                "reason": "schema_mismatch",
            }

    # Slice suffix if --start-step is provided.
    if start_step is not None:
        comp_a = [r for r in recs_a if r.step >= start_step]
        comp_b = [r for r in recs_b if r.step >= start_step]
        if not comp_a or not comp_b:
            violations.append(Violation(
                "empty_overlap",
                "error",
                f"No overlapping rows at or after --start-step {start_step} (rows_a={len(comp_a)}, rows_b={len(comp_b)})",
                {"start_step": start_step, "rows_a": len(comp_a), "rows_b": len(comp_b)},
            ))
        else:
            if comp_a[0].step != start_step:
                violations.append(Violation(
                    "start_step_missing",
                    "error",
                    f"Trace A has no row at exact --start-step {start_step} (first step >= N is {comp_a[0].step})",
                    {"trace": "a", "start_step": start_step, "actual_first_step": comp_a[0].step},
                ))
            if comp_b[0].step != start_step:
                violations.append(Violation(
                    "start_step_missing",
                    "error",
                    f"Trace B has no row at exact --start-step {start_step} (first step >= N is {comp_b[0].step})",
                    {"trace": "b", "start_step": start_step, "actual_first_step": comp_b[0].step},
                ))
            if comp_a[-1].step != comp_b[-1].step:
                violations.append(Violation(
                    "end_step_mismatch",
                    "error",
                    f"End step mismatch on suffix >= {start_step}: Trace A ends at {comp_a[-1].step}, Trace B ends at {comp_b[-1].step}",
                    {"start_step": start_step, "end_step_a": comp_a[-1].step, "end_step_b": comp_b[-1].step},
                ))
    else:
        comp_a = recs_a
        comp_b = recs_b

    # Determine canonical field comparison order (alignment keys first, then rest in header order).
    ordered_fields: list[str] = []
    for k in ("step", "tick", "body_id", "entity_id", "id", "handle"):
        if k in set_a and k in set_b:
            ordered_fields.append(k)
    for k in fields_a:
        if k in set_b and k not in ordered_fields:
            ordered_fields.append(k)

    has_kinematic_floats = any(
        classify_field(f) in ("pos", "rot", "vel", "ang_vel", "energy") for f in ordered_fields
    )

    # Row-by-row strict alignment and comparison.
    common_len = min(len(comp_a), len(comp_b))
    max_diffs: dict[str, float] = {}
    digest_mismatches = 0
    rows_compared = 0

    for idx in range(common_len):
        ra = comp_a[idx]
        rb = comp_b[idx]
        rows_compared += 1

        if ra.key != rb.key:
            diff_field = "step" if ra.step != rb.step else "body_id"
            val_a = ra.step if diff_field == "step" else ra.body_id
            val_b = rb.step if diff_field == "step" else rb.body_id
            div = {
                "row_index": idx,
                "step": ra.step,
                "body_id": ra.body_id,
                "field": diff_field,
                "val_a": val_a,
                "val_b": val_b,
                "abs_diff": abs(val_a - val_b) if isinstance(val_a, int) and isinstance(val_b, int) else None,
                "rel_diff": None,
                "tolerance": 0,
                "raw_line_a": ra.raw_line,
                "raw_line_b": rb.raw_line,
                "line_a": ra.line,
                "line_b": rb.line,
                "reason": "key_mismatch",
            }
            if first_divergence is None:
                first_divergence = div
            violations.append(Violation(
                "key_mismatch",
                "error",
                f"Alignment mismatch at row_index={idx}: A has {ra.key}, B has {rb.key}",
                div,
            ))
            break

        # Check per-row extra/missing keys (can happen in JSONL if one row omits a key).
        keys_a = set(ra.fields.keys())
        keys_b = set(rb.fields.keys())
        if keys_a != keys_b:
            missing_field = sorted((keys_a - keys_b) | (keys_b - keys_a))[0]
            div = {
                "row_index": idx,
                "step": ra.step,
                "body_id": ra.body_id,
                "field": missing_field,
                "val_a": ra.fields.get(missing_field, "<missing>"),
                "val_b": rb.fields.get(missing_field, "<missing>"),
                "abs_diff": None,
                "rel_diff": None,
                "tolerance": 0,
                "raw_line_a": ra.raw_line,
                "raw_line_b": rb.raw_line,
                "line_a": ra.line,
                "line_b": rb.line,
                "reason": "row_field_mismatch",
            }
            if first_divergence is None:
                first_divergence = div
            violations.append(Violation(
                "row_field_mismatch",
                "error",
                f"Row fields differ at step={ra.step}, body_id={ra.body_id!r}, field='{missing_field}'",
                div,
            ))
            break

        row_fields = [f for f in ordered_fields if f in ra.fields]
        for k in ra.fields:
            if k not in row_fields:
                row_fields.append(k)

        row_failed = False
        for field in row_fields:
            va = ra.fields[field]
            vb = rb.fields[field]

            if _is_numeric_scalar(va) and _is_numeric_scalar(vb) and math.isfinite(float(va)) and math.isfinite(float(vb)):
                d = abs(float(va) - float(vb))
                if field not in max_diffs or d > max_diffs[field]:
                    max_diffs[field] = d

            passed, info = _compare_scalar_field(
                field,
                va,
                vb,
                mode=mode,
                tolerances=tol,
                strict_signed_zero=strict_signed_zero,
                has_kinematic_floats=has_kinematic_floats,
                strict_digest=strict_digest,
            )
            if passed:
                if info and info.get("info_only"):
                    digest_mismatches += 1
                continue

            info = info or {}
            div = {
                "row_index": idx,
                "step": ra.step,
                "body_id": ra.body_id,
                "field": field,
                "val_a": va,
                "val_b": vb,
                "abs_diff": info.get("abs_diff"),
                "rel_diff": info.get("rel_diff"),
                "tolerance": info.get("tolerance"),
                "raw_line_a": ra.raw_line,
                "raw_line_b": rb.raw_line,
                "line_a": ra.line,
                "line_b": rb.line,
                "reason": info.get("reason", "value_mismatch"),
            }
            if first_divergence is None:
                first_divergence = div
            violations.append(Violation(
                info.get("reason", "value_mismatch"),
                "error",
                (
                    f"Divergence at row_index={idx}, step={ra.step}, body_id={ra.body_id!r}, "
                    f"field='{field}': A={va!r} vs B={vb!r} "
                    f"(abs_diff={info.get('abs_diff')}, tol={info.get('tolerance')})"
                ),
                div,
            ))
            row_failed = True
            break
        if row_failed:
            break

    # Strict length / truncated tail check even if the common prefix matched completely!
    if len(comp_a) != len(comp_b) and (comp_a or comp_b):
        extra_rec = comp_a[common_len] if len(comp_a) > len(comp_b) else comp_b[common_len]
        is_a_longer = len(comp_a) > len(comp_b)
        div = {
            "row_index": common_len,
            "step": extra_rec.step,
            "body_id": extra_rec.body_id,
            "field": "row_count",
            "val_a": len(comp_a),
            "val_b": len(comp_b),
            "abs_diff": abs(len(comp_a) - len(comp_b)),
            "rel_diff": None,
            "tolerance": 0,
            "raw_line_a": extra_rec.raw_line if is_a_longer else None,
            "raw_line_b": None if is_a_longer else extra_rec.raw_line,
            "line_a": extra_rec.line if is_a_longer else None,
            "line_b": None if is_a_longer else extra_rec.line,
            "reason": "truncated_tail" if start_step is not None else "length_mismatch",
        }
        if first_divergence is None:
            first_divergence = div
        violations.append(Violation(
            "truncated_tail" if start_step is not None else "length_mismatch",
            "error",
            f"Trajectory row count mismatch: A has {len(comp_a)} rows, B has {len(comp_b)} rows (common prefix={common_len})",
            div,
        ))

    # Fallback: if a non-finite value appeared outside the compared slice (e.g. before --start-step), still populate first_divergence.
    if first_divergence is None:
        for v in violations:
            if v.rule == "non_finite_value":
                first_divergence = {
                    "row_index": None,
                    "step": v.detail.get("step"),
                    "body_id": v.detail.get("body_id"),
                    "field": v.detail.get("field"),
                    "val_a": v.detail.get("value") if v.detail.get("trace") == str(path_a) else None,
                    "val_b": v.detail.get("value") if v.detail.get("trace") == str(path_b) else None,
                    "abs_diff": None,
                    "rel_diff": None,
                    "tolerance": 0.0,
                    "raw_line_a": v.detail.get("raw_line") if v.detail.get("trace") == str(path_a) else None,
                    "raw_line_b": v.detail.get("raw_line") if v.detail.get("trace") == str(path_b) else None,
                    "line_a": v.detail.get("line") if v.detail.get("trace") == str(path_a) else None,
                    "line_b": v.detail.get("line") if v.detail.get("trace") == str(path_b) else None,
                    "reason": "non_finite_value",
                }
                break

    # Optional energy conservation / damped non-increase check on compared slices.
    energy_report: dict[str, Any] | None = None
    if check_energy is not None and comp_a and comp_b:
        rep_a, ev_a = _check_energy_trace(
            comp_a,
            trace_label=str(path_a),
            energy_mode=check_energy,
            energy_field=energy_field,
            energy_aggregation=energy_aggregation,
            energy_drift_rel=energy_drift_rel,
            energy_increase_rel=energy_increase_rel,
            energy_abs_eps=energy_abs_eps,
        )
        rep_b, ev_b = _check_energy_trace(
            comp_b,
            trace_label=str(path_b),
            energy_mode=check_energy,
            energy_field=energy_field,
            energy_aggregation=energy_aggregation,
            energy_drift_rel=energy_drift_rel,
            energy_increase_rel=energy_increase_rel,
            energy_abs_eps=energy_abs_eps,
        )
        violations.extend(ev_a)
        violations.extend(ev_b)
        energy_report = {
            "ok": rep_a["ok"] and rep_b["ok"],
            "mode": check_energy,
            "trace_a": rep_a,
            "trace_b": rep_b,
        }

    return make_report(
        resolved_fmt=fmt_a,
        rows_a_total=len(recs_a),
        rows_b_total=len(recs_b),
        rows_compared=rows_compared,
        step_range_a=step_range_a,
        step_range_b=step_range_b,
        process_info=process_info,
        energy_report=energy_report,
        digest_mismatches=digest_mismatches,
        max_diffs=max_diffs,
    )


def _parse_col_tol(spec: str) -> tuple[str, float]:
    if "=" not in spec:
        raise argparse.ArgumentTypeError(f"Expected COLUMN=VALUE for --tol-col, got {spec!r}")
    name, raw = spec.split("=", 1)
    name = name.strip()
    if not name:
        raise argparse.ArgumentTypeError(f"Empty column name in --tol-col {spec!r}")
    try:
        val = float(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid float tolerance in --tol-col {spec!r}: {exc}") from exc
    if not math.isfinite(val) or val < 0.0:
        raise argparse.ArgumentTypeError(f"Tolerance must be a non-negative finite float: {spec!r}")
    return name, val


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Audit Simivo R8 rigid-body trajectory determinism (exact same-arch or cross-arch with tolerances)."
    )
    parser.add_argument("--trace-a", required=True, type=Path, help="Reference trajectory file (CSV or JSONL)")
    parser.add_argument("--trace-b", required=True, type=Path, help="Candidate trajectory file (CSV or JSONL)")
    parser.add_argument(
        "--mode",
        choices=("exact", "cross-arch"),
        default="exact",
        help="Comparison mode: 'exact' (0 tolerance) or 'cross-arch' (0 tol on int/bool/topology, predefined float tolerances)",
    )
    parser.add_argument("--format", choices=("auto", "csv", "jsonl"), default="auto", help="Input trace format")
    parser.add_argument(
        "--expect-schema",
        choices=tuple(sorted(NAMED_SCHEMAS.keys())),
        default=None,
        help="Enforce exact column header contract (e.g. 'simivo-physics-r8': 11-column PhysicsWorld::format_trace_rows CSV)",
    )
    parser.add_argument(
        "--start-step",
        type=int,
        default=None,
        help="Compare suffix starting at exact step N (e.g. mid-run snapshot-restored suffix vs continuous run)",
    )
    parser.add_argument(
        "--strict-signed-zero",
        action="store_true",
        help="In exact mode, fail when comparing +0.0 against -0.0 (default canonicalizes -0.0 to +0.0)",
    )
    parser.add_argument(
        "--strict-digest",
        action="store_true",
        help="In cross-arch mode, also fail on bitwise digest column mismatches",
    )
    parser.add_argument("--tol-pos", type=float, default=DEFAULT_TOL_POS, help="Cross-arch position tolerance (default: 1e-6)")
    parser.add_argument("--tol-rot", type=float, default=DEFAULT_TOL_ROT, help="Cross-arch rotation tolerance (default: 1e-6)")
    parser.add_argument("--tol-vel", type=float, default=DEFAULT_TOL_VEL, help="Cross-arch linear velocity tolerance (default: 1e-5)")
    parser.add_argument("--tol-ang-vel", type=float, default=DEFAULT_TOL_ANG_VEL, help="Cross-arch angular velocity tolerance (default: 1e-5)")
    parser.add_argument("--tol-energy-rel", type=float, default=DEFAULT_TOL_ENERGY_REL, help="Cross-arch relative energy tolerance (default: 1e-4)")
    parser.add_argument("--tol-energy-abs", type=float, default=DEFAULT_TOL_ENERGY_ABS, help="Cross-arch absolute floor for near-zero energy (default: 1e-6)")
    parser.add_argument("--tol-default-float", type=float, default=DEFAULT_TOL_DEFAULT_FLOAT, help="Cross-arch fallback float tolerance for unclassified float columns (default: 1e-6)")
    parser.add_argument("--tol-col", action="append", type=_parse_col_tol, default=[], help="Override cross-arch tolerance for a specific column: NAME=VAL")

    parser.add_argument(
        "--check-energy",
        choices=("elastic", "damped"),
        default=None,
        help="Verify physical energy bounds: 'elastic' (conserved within drift limit) or 'damped' (monotonically non-increasing)",
    )
    parser.add_argument("--energy-field", default=None, help="Explicit energy column name for --check-energy")
    parser.add_argument("--energy-aggregation", choices=("auto", "sum", "step"), default="auto", help="How to aggregate energy per step")
    parser.add_argument("--energy-drift-rel", type=float, default=DEFAULT_ENERGY_DRIFT_REL, help="Max relative energy drift allowed in elastic mode (default: 1e-3)")
    parser.add_argument("--energy-increase-rel", type=float, default=DEFAULT_ENERGY_INCREASE_REL, help="Max relative step noise allowed in damped mode (default: 1e-5)")
    parser.add_argument("--energy-abs-eps", type=float, default=DEFAULT_ENERGY_ABS_EPS, help="Absolute epsilon floor for energy checks (default: 1e-6)")

    parser.add_argument("--meta-a", type=Path, default=None, help="JSON run metadata file for trace A (must include integer 'pid')")
    parser.add_argument("--meta-b", type=Path, default=None, help="JSON run metadata file for trace B (must include integer 'pid')")
    parser.add_argument(
        "--require-distinct-process",
        action="store_true",
        help="Require distinct trace files and distinct positive integer PIDs for trace A and trace B",
    )
    parser.add_argument(
        "--allow-same-file",
        action="store_true",
        help="Allow trace A and trace B to point to the same path (ignored when --require-distinct-process is set)",
    )
    parser.add_argument("--out", type=Path, default=None, help="Optional output path for JSON report")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    tolerances = Tolerances(
        pos=args.tol_pos,
        rot=args.tol_rot,
        vel=args.tol_vel,
        ang_vel=args.tol_ang_vel,
        energy_rel=args.tol_energy_rel,
        energy_abs=args.tol_energy_abs,
        default_float=args.tol_default_float,
        column_overrides=dict(args.tol_col),
    )

    report = compare_rigid_trajectories(
        args.trace_a,
        args.trace_b,
        mode=args.mode,
        fmt=args.format,
        expect_schema=args.expect_schema,
        start_step=args.start_step,
        tolerances=tolerances,
        strict_signed_zero=args.strict_signed_zero,
        strict_digest=args.strict_digest,
        check_energy=args.check_energy,
        energy_field=args.energy_field,
        energy_aggregation=args.energy_aggregation,
        energy_drift_rel=args.energy_drift_rel,
        energy_increase_rel=args.energy_increase_rel,
        energy_abs_eps=args.energy_abs_eps,
        meta_a=args.meta_a,
        meta_b=args.meta_b,
        require_distinct_process=args.require_distinct_process,
        allow_same_file=args.allow_same_file,
    )

    payload = json.dumps(report, indent=2, ensure_ascii=False)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(payload + "\n", encoding="utf-8")
    print(payload)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
