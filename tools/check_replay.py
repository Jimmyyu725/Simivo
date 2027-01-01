#!/usr/bin/env python3
"""Check fresh V2 recordings and optionally replay read-only V1 evidence in place."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess

HEADER = "step scenario generation tick state_hash selected selection_hash commands command_hash affected jam queued moving arrived engaged_a engaged_b".split()
V1 = b"SIMIVO-REPLAY/1"
V2 = b"SIMIVO-REPLAY/2"
RULES = "simivo-r5-regroup"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def run(binary, mode, source, target, success):
    cmd = [str(binary), mode, str(source), str(target)]
    child = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    stdout, stderr = child.communicate()
    result = dict(command=cmd, pid=child.pid, exit=child.returncode, stdout=stdout, stderr=stderr)
    target.with_suffix(".run.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    require((child.returncode == 0) == success and target.is_file() == success, str(result))
    require(child.returncode in (0, 1), f"unexpected exit: {result}")
    return result


def checksum(data):
    value = 0xcbf29ce484222325
    for b in data:
        value = ((value ^ b) * 0x100000001b3) & 0xffffffffffffffff
    return value


def validate(trace, mixed, raw, version):
    header, data, end, tail = raw.split(b"\n")
    require(header == version and not tail and end == f"END {checksum(data):016x}".encode(), "archive envelope")
    tape = json.loads(data)
    if version == V1:
        require("rules" not in tape, "unexpected rules in V1")
        prefix = b""
    else:
        require(version == V2 and tape["rules"] == RULES, "unsupported replay rules")
        prefix = V2 + b"\n" + RULES.encode() + b"\n"
    contents = trace.read_bytes()
    lines = contents.split(b"\n")
    reader = csv.DictReader(line.decode("utf-8") for line in lines)
    require(reader.fieldnames == HEADER, "missing fields")
    rows = list(reader)
    require(tape["steps"] == len(tape["frames"]) == len(rows) == 300, "incomplete recording")
    require(len(lines) == len(rows) + 2 and not lines[-1], "unexpected CSV line endings")
    for i, r in enumerate(rows, 1):
        require(None not in r and None not in r.values(), f"wrong column count at {i}")
        frame = tape["frames"][i - 1]
        require(frame["step"] == i and frame["expected"] == checksum(prefix + lines[i]), f"frame digest at {i}")
        gen, first, name = (1, 1, "sandbox")
        if mixed and i >= 101:
            gen, first, name = (2, 101, "city") if i < 171 else (3, 171, "battle") if i < 271 else (4, 271, "sandbox")
        require((r["scenario"], int(r["generation"]), int(r["step"]), int(r["tick"])) ==
                (name, gen, i, i - first + 1), f"clock at {i}")
        if i == first:
            require(int(r["selected"]) == 0, f"selection leaked at {i}")
            if i > 1:
                require(r["jam"] == "0", f"jam leaked at {i}")
        if name == "city":
            require(sum(int(r[k]) for k in ("queued", "moving", "arrived")) == 1000, f"vehicle count at {i}")
    require(int(rows[7]["selected"]) > 0 and int(rows[8]["commands"]) == 2, "empty box or input order")
    require(rows[0]["jam"] == "1" and rows[79]["jam"] == "0", "jam toggle")
    if mixed:
        require(int(rows[172]["affected"]) > 0, "attack had no recipients")
    return hashlib.sha256(contents).hexdigest()


def mutations(raw):
    header, data, _, _ = raw.split(b"\n")
    yield "short", raw[:-15]
    yield "trailing", raw + b"X"
    yield "version", raw.replace(header, b"SIMIVO-REPLAY/3", 1)
    for case in ("unknown", "count", "step", "same_type", "stale", "reorder"):
        tape = json.loads(data)
        move = tape["frames"][8]["inputs"][1]["Apply"]
        if case == "unknown":
            move["command"] = {"Unknown": {}}
        elif case == "count":
            tape["events"] += 1
        elif case == "step":
            tape["frames"][20]["step"] -= 1
        elif case == "same_type":
            move["command"]["Move"]["to"][0] = 1050.0
        elif case == "stale":
            move["generation"] += 1
        else:
            tape["frames"][8]["inputs"].reverse()
        payload = json.dumps(tape, separators=(",", ":")).encode()
        yield case, header + b"\n" + payload + f"\nEND {checksum(payload):016x}\n".encode()


def check_legacy(binary, legacy_root, tag, output, current):
    source = legacy_root / tag / "world.rec"
    raw = source.read_bytes()
    trace = output / "legacy.csv"
    result = run(binary, "replay", source, trace, True)
    require(source.read_bytes() == raw, "legacy archive changed during playback")
    digest = validate(trace, tag == "mixed", raw, V1)
    reference = source.with_name("record.csv")
    contents = trace.read_bytes()
    if reference.exists():
        require(reference.read_bytes() == contents, "legacy replay differs from original CSV")
    # Report the actual change boundary; never substitute V2 results for V1 expectations.
    pairs = zip(contents.splitlines()[1:], current.read_bytes().splitlines()[1:], strict=True)
    first = next((i for i, (old, new) in enumerate(pairs, 1) if old != new), None)
    print(tag, "legacy", result["pid"], digest, "first_changed_step", first)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("binary", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--legacy-root", type=Path, help="read-only directory containing {sandbox,mixed}/world.rec (V1)")
    args = ap.parse_args()
    for tag in ("sandbox", "mixed"):
        root = args.output / tag
        root.mkdir(parents=True, exist_ok=False)
        source, before, after = root / "world.rec", root / "record.csv", root / "replay.csv"
        a = run(args.binary, "record" if tag == "sandbox" else "record-mixed", source, before, True)
        raw = source.read_bytes()
        b = run(args.binary, "replay", source, after, True)
        require(a["pid"] != b["pid"], "expected different recorder and player processes")
        require(source.read_bytes() == raw, "archive changed during playback")
        digest = validate(before, tag == "mixed", raw, V2)
        require(before.read_bytes() == after.read_bytes(), "replay divergence")
        print(tag, a["pid"], b["pid"], digest)
        if args.legacy_root:
            check_legacy(args.binary, args.legacy_root, tag, root, after)
        for case, bad in mutations(raw):
            path = root / f"bad-{case}.rec"
            path.write_bytes(bad)
            failure = run(args.binary, "replay", path, path.with_suffix(".csv"), False)
            if case == "version":
                require("unknown replay version" in failure["stderr"], str(failure))
            if case in ("same_type", "reorder"):
                require("diverged at step 9" in failure["stderr"], str(failure))
            print(tag, case, "rejected", failure["exit"])


if __name__ == "__main__":
    main()
