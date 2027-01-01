#!/usr/bin/env python3
"""Check eight GPU probes per submission; count motion only on adjacent valid presents.

Run motion.py RUN_DIRECTORY or motion.py --self-test. Pair counts are frame
pairs unless explicitly labelled actor pairs. A same-tick pair needs at least
one comparable actor at the same tick. Only two blends prove interpolation.
"""
import argparse
import csv
import io
import json
import math
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

MOTION = ("frame drawable_id scene generation tick slot actor_generation alive visible "
          "continuous alpha prev_x prev_y x y draw_x draw_y angle reason").split()
PRESENTED = "frame drawable_id presented_ns callback_ns".split()
FLAGS = {"alive", "visible", "continuous"}
FLOATS = {"alpha", "prev_x", "prev_y", "x", "y", "draw_x", "draw_y", "angle"}
EPS = 0.001  # Absolute world-space tolerance for Metal float32 mix and CSV rounding.


def require(ok, message):
    if not ok:
        raise ValueError(message)


def records(stream, fields):
    reader = csv.DictReader(stream, strict=True)
    header = reader.fieldnames or []
    for name in fields:
        require(header.count(name) == 1, f"missing or duplicate column: {name}")
    for row in reader:
        values = {}
        for name in fields:
            value = (row[name] or "").strip()
            where = f"line {reader.line_num}: invalid {name}"
            if name in FLAGS:
                require(value in ("0", "1", "true", "false"), where)
                value = value in ("1", "true")
            elif name in FLOATS:
                value = float(value)
                require(math.isfinite(value), where)
            elif name in ("scene", "reason"):
                require(value, where)
            else:
                require(value.isascii() and value.isdecimal(), where)
                value = int(value)
            values[name] = value
        yield SimpleNamespace(**values)


def read_frames(stream):
    frames = {}
    for p in records(stream, MOTION):
        slots = frames.setdefault(p.frame, {})
        require(p.slot not in slots, f"frame {p.frame}: duplicate slot {p.slot}")
        p.world = (p.scene, p.generation)
        p.prev = (p.prev_x, p.prev_y)
        p.pos = (p.x, p.y)
        p.draw = (p.draw_x, p.draw_y)
        p.drawable = p.alive and p.visible and p.reason not in ("hidden", "dead")
        slots[p.slot] = p
    require(frames, "empty motion trace")
    for number in range(1, len(frames) + 1):
        slots = frames.get(number, {})
        require(len(slots) == 8, f"frame {number}: expected eight slots")
        first = next(iter(slots.values()))
        # Prior-pair probes and current-only probes can have different ticks.
        require(all((p.drawable_id, p.world) == (first.drawable_id, first.world)
                    for p in slots.values()), f"frame {number}: inconsistent metadata")
        blends = {(p.tick, p.alpha) for p in slots.values() if p.reason == "blend"}
        require(len(blends) <= 1, f"frame {number}: inconsistent blend phase")
        yield first, slots


def check_probe(p, old, world_changed):
    """Remember the origin across repeated draws, including intervening raw rows."""
    where = f"frame {p.frame}, slot {p.slot}"
    require(0 <= p.alpha <= 1, f"{where}: alpha out of range")
    same_actor = old is not None and not world_changed and old.actor_generation == p.actor_generation
    if same_actor:
        require(p.tick >= old.tick, f"{where}: tick regressed")
    repeated = same_actor and old.tick == p.tick
    if world_changed or (old is not None and not same_actor) or not p.drawable:
        p.origin = None
    elif repeated:
        if old.drawable:
            require(p.pos == old.pos, f"{where}: current point changed within tick")
        p.origin = old.origin
    elif same_actor and p.tick == old.tick + 1:
        p.origin = old.pos if old.drawable else None
    else:
        # At trace start or after multiple steps, the penultimate tick is unobserved.
        p.origin = p.prev

    blend = p.reason == "blend"
    repeat_blend = blend and repeated and old.reason == "blend"
    dx, dy = p.x - p.prev_x, p.y - p.prev_y
    if not blend:
        require(math.dist(p.draw, p.pos) <= EPS, f"{where}: {p.reason} did not snap to current")
    else:
        require(p.drawable and p.continuous and p.tick > 0, f"{where}: ineligible blend")
        require(p.origin == p.prev, f"{where}: broken history or identity")
        expected = (p.prev_x + p.alpha * dx, p.prev_y + p.alpha * dy)
        require(math.dist(p.draw, expected) <= EPS, f"{where}: incorrect blend")
        if repeat_blend:
            require(p.alpha >= old.alpha, f"{where}: blend ran backwards")

    # Only battle units steer. In +Y-down world coordinates the shader turns
    # along the shortest arc from an unlogged starting angle, not instantly.
    if p.scene == "battle" and p.drawable and p.continuous and (dx or dy):
        target = math.atan2(dy, dx)
        remaining = math.remainder(p.angle - target, math.tau)
        fraction = p.alpha if blend else 1
        require(abs(remaining) <= math.pi * (1 - fraction) + EPS, f"{where}: wrong heading")
        if repeat_blend and old.alpha < 1:
            before = math.remainder(old.angle - target, math.tau)
            if abs(before) < math.pi - EPS:  # Either sign can describe a half-turn.
                predicted = before * (1 - p.alpha) / (1 - old.alpha)
                require(abs(remaining - predicted) <= EPS, f"{where}: inconsistent turn")


def audit(motion, presented):
    callbacks = {}
    for c in records(presented, PRESENTED):
        require(c.frame not in callbacks, f"frame {c.frame}: duplicate callback")
        callbacks[c.frame] = c

    counts = dict.fromkeys((
        "frames rows moving_blend_rows presented_frames missing_callbacks drawable_mismatches invalid_timestamps "
        "presented_pairs same_tick_pairs moved_pairs same_tick_moved_pairs same_tick_blend_pairs "
        "actor_pairs moved_actor_pairs same_tick_actor_pairs same_tick_moved_actor_pairs"
    ).split(), 0)
    counts["callbacks"] = len(callbacks)
    reasons = Counter()
    previous, last, last_valid, stamp = None, {}, False, 0
    for f, slots in read_frames(motion):
        counts["frames"] += 1
        counts["rows"] += len(slots)
        same_world = previous is not None and f.world == previous.world
        if same_world:
            require(slots.keys() == last.keys(), f"frame {f.frame}: probe slots changed")

        # Callback arrival order and callback_ns are not the presentation clock.
        callback = callbacks.pop(f.frame, None)
        valid = False
        if callback is None:
            counts["missing_callbacks"] += 1
        elif callback.drawable_id != f.drawable_id:
            counts["drawable_mismatches"] += 1
        elif callback.presented_ns <= stamp:
            counts["invalid_timestamps"] += 1
        else:
            stamp = callback.presented_ns
            valid = True
            counts["presented_frames"] += 1

        pair = valid and last_valid and same_world
        counts["presented_pairs"] += pair
        repeated = moved = repeated_move = blended = False
        for slot, p in slots.items():
            reasons[p.reason] += 1
            old = last.get(slot)
            check_probe(p, old, previous is not None and not same_world)
            counts["moving_blend_rows"] += p.reason == "blend" and p.prev != p.pos
            if not (pair and old.drawable and p.drawable and old.actor_generation == p.actor_generation):
                continue
            same_tick = p.tick == old.tick
            repeated |= same_tick
            counts["actor_pairs"] += 1
            counts["same_tick_actor_pairs"] += same_tick
            if math.dist(old.draw, p.draw) > EPS:
                moved = True
                repeated_move |= same_tick
                counts["moved_actor_pairs"] += 1
                counts["same_tick_moved_actor_pairs"] += same_tick
                if same_tick and old.reason == p.reason == "blend" and p.alpha > old.alpha and p.pos != p.prev:
                    blended = True
        counts["same_tick_pairs"] += repeated
        counts["moved_pairs"] += moved
        counts["same_tick_moved_pairs"] += repeated_move
        counts["same_tick_blend_pairs"] += blended
        previous, last, last_valid = f, slots, valid
    require(not callbacks, "callback for unknown frame")
    return dict(counts, reasons=dict(reasons))


def check(folder):
    folder = Path(folder)
    with (folder / "motion.csv").open(encoding="utf-8", newline="") as motion, \
         (folder / "presented.csv").open(encoding="utf-8", newline="") as presented:
        return audit(motion, presented)


def fixture():
    """A downward turn, a held frame, a respawn and a world reset at the same tick."""
    rows, callbacks = [], []
    for frame, alpha in enumerate((0, .25, .75, .75, 1, 1), 1):
        drawable = frame % 3
        callbacks.append(dict(frame=frame, drawable_id=drawable, presented_ns=100 * frame,
                              callback_ns=100 * frame + 20))
        for i, slot in enumerate((0, 1, 8, 15, 16, 31, 3, 24)):
            reason = ("raw", "raw", "hidden", "dead", "paused", "step", "break", "raw")[i]
            x = y = prev_y = draw_y = 4
            angle = 0
            if i == 0 and 2 <= frame <= 4:
                reason, y, draw_y, angle = "blend", 12, 4 + 8 * alpha, math.pi / 2 * alpha
            elif i == 0 and frame >= 5:
                reason, y, prev_y, draw_y = "break", frame * 10, frame * 10, frame * 10
            elif i in (2, 3):
                y = prev_y = draw_y = frame + i
            rows.append(dict(frame=frame, drawable_id=drawable, scene="battle", generation=1 + (frame == 6),
                             tick=int(frame > 1), slot=slot, actor_generation=int(i == 0 and frame == 5),
                             alive=int(i != 3), visible=int(i not in (2, 3)), continuous=int(reason == "blend"),
                             alpha=alpha, prev_x=x, prev_y=prev_y, x=x, y=y, draw_x=x, draw_y=draw_y,
                             angle=angle, reason=reason))
    return rows, callbacks


def self_test():
    def table(fields, rows):
        stream = io.StringIO()
        writer = csv.DictWriter(stream, fields + ["ignored"])
        writer.writeheader()
        writer.writerows(rows)
        stream.seek(0)
        return stream

    rows, callbacks = fixture()

    def run(samples=rows, stamps=callbacks):
        return audit(table(MOTION, samples), table(PRESENTED, reversed(stamps)))

    baseline = run()
    expected = dict(frames=6, rows=48, presented_frames=6, presented_pairs=4, same_tick_pairs=3,
                    moved_pairs=2, same_tick_moved_pairs=1, same_tick_blend_pairs=1,
                    actor_pairs=23, moved_actor_pairs=2, same_tick_actor_pairs=17, same_tick_moved_actor_pairs=1)
    for key, value in expected.items():
        require(baseline[key] == value, f"{key}: expected {value}, got {baseline[key]}")

    # The moving actor advances while its neighbours repeat. Do not combine
    # one slot's repeated tick with a different slot's displacement.
    mixed = [dict(r, tick=2, prev_y=12, y=20, draw_y=18, angle=math.pi / 2)
             if r["slot"] == 0 and r["frame"] in (3, 4) else r for r in rows]
    summary = run(list(reversed(mixed)))
    require(summary["same_tick_pairs"] == 3 and summary["same_tick_moved_pairs"] == 0,
            "mixed-tick motion credited")
    snaps = [dict(r, reason="paused", draw_y=12, angle=math.pi / 2, alpha=1)
             if r["slot"] == 0 and r["frame"] in (3, 4) else r for r in rows]
    summary = run(snaps)
    require(summary["same_tick_moved_pairs"] == 1 and summary["same_tick_blend_pairs"] == 0,
            "pause snap credited as interpolation")

    # Invalid endpoints break adjacency, even when the next good frame has the same tick.
    invalid = [("missing_callbacks", None), ("drawable_mismatches", {"drawable_id": 99}),
               ("invalid_timestamps", {"presented_ns": 0}), ("invalid_timestamps", {"presented_ns": 200}),
               ("invalid_timestamps", {"presented_ns": 150})]
    for key, change in invalid:
        stamps = callbacks.copy()
        if change is None:
            stamps.pop(2)
        else:
            stamps[2] = dict(stamps[2], **change)
        summary = run(stamps=stamps)
        require(summary[key] == 1 and summary["presented_frames"] == 5 and summary["same_tick_moved_pairs"] == 0,
                f"invalid presentation credited: {change}")

    rejected = []

    def reject(name, match, samples=rows, stamps=callbacks):
        try:
            run(samples, stamps)
        except ValueError as error:
            require(match in str(error), f"{name}: unexpected failure: {error}")
            rejected.append(name)
        else:
            raise AssertionError(f"accepted {name}")

    reject("missing slot", "eight slots", rows[:-1])
    reject("duplicate slot", "duplicate slot", rows + rows[:1])
    reject("duplicate callback", "duplicate callback", stamps=callbacks + callbacks[:1])
    reject("orphan callback", "unknown frame", stamps=callbacks + [dict(callbacks[0], frame=7)])
    for name, index, change, match in (
        ("metadata", 9, dict(drawable_id=10), "inconsistent metadata"),
        ("tick regression", 17, dict(tick=0), "tick regressed"),
        ("slot drift", 9, dict(slot=99), "slots changed"),
        ("nonfinite", 8, dict(angle="nan"), "invalid angle"),
        ("bad flag", 8, dict(continuous=2), "invalid continuous"),
        ("bad alpha", 8, dict(alpha=1.01), "alpha out of range"),
        ("wrong draw", 8, dict(draw_x=5), "incorrect blend"),
        ("broken blend", 8, dict(continuous=0), "ineligible blend"),
        ("invisible blend", 8, dict(visible=0), "ineligible blend"),
        ("hidden origin", 0, dict(visible=0, reason="hidden"), "broken history"),
        ("dead origin", 0, dict(alive=0, reason="dead"), "broken history"),
        ("stale origin", 8, dict(prev_y=8, draw_y=9), "broken history"),
        ("respawn trail", 16, dict(actor_generation=1), "broken history"),
        ("changed snapshot", 16, dict(y=16, draw_y=13), "current point changed"),
        ("reversed turn", 16, dict(angle=-math.pi / 2), "wrong heading"),
        ("turn drift", 16, dict(angle=math.pi / 2), "inconsistent turn"),
        ("rewind", 24, dict(alpha=.5, draw_y=8, angle=math.pi / 4), "backwards"),
    ):
        samples = rows.copy()
        samples[index] = dict(samples[index], **change)
        reject(name, match, samples)
    for reason in ("paused", "step", "hidden", "dead", "break", "raw", "fog", "stall"):
        samples = rows.copy()
        samples[8] = dict(rows[8], reason=reason)
        reject(f"{reason} trail", "did not snap", samples)
    for field, value in (("scene", "city"), ("generation", 2)):
        samples = [dict(r, **{field: value}) if r["frame"] == 3 else r for r in rows]
        reject(f"{field} trail", "broken history", samples)
    return dict(self_test="passed", invalid_presentations=len(invalid), rejected=len(rejected), cases=rejected)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test == (args.folder is not None):
        parser.error("provide a run directory or --self-test")
    try:
        print(json.dumps(self_test() if args.self_test else check(args.folder), indent=2))
    except (OSError, csv.Error, ValueError) as exc:
        parser.exit(1, f"motion audit failed: {exc}\n")
