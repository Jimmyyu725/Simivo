"""Audit Metal submissions, displayed frames and command feedback (not unit motion)."""
import argparse
import csv
import json
import math
from pathlib import Path


SMOKE = "NSWindow.sendEvent/local"
EXERCISE = SMOKE + "/no-capture"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def timing(values):
    delta = [(b - a) / 1e6 for a, b in zip(values, values[1:])]
    require(delta and min(delta) > 0, "clock is not strictly increasing")
    ranks = sorted(delta)
    return dict(intervals=len(delta), ms=(values[-1]-values[0])/1e6,
                hz=len(delta)*1e9/(values[-1]-values[0]),
                p95=ranks[math.ceil(.95*len(delta))-1], p99=ranks[math.ceil(.99*len(delta))-1],
                peak=ranks[-1], over20=sum(i > 20 for i in delta))


def read_table(directory, name):
    with (directory / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def valid_presentations(frames, shown):
    # Callbacks may arrive out of order. A drawable ID alone is not unique.
    valid = {}
    last = None
    for row in frames:
        frame = int(row["frame"])
        callback = shown.get(frame)
        if not callback or not callback.get("presented_ns") or row["visible"] != "1":
            continue
        stamp = int(callback["presented_ns"])
        if (row["drawable_id"] and callback["drawable_id"] == row["drawable_id"]
                and stamp > 0 and stamp >= int(row["submit_ns"])
                and (last is None or stamp > last)):
            valid[frame] = stamp
            last = stamp
    return valid


def benchmark(meta, frames, shown):
    window = frames[60:]
    require(len(window) >= 301, "need 301 timestamps after warmup")
    speed = float(window[0]["speed"])
    speeds = (0.25, 0.5, 1, 2, 4) if meta.get("motionProbe") else (1, 2, 4)
    require(speed in speeds and meta.get("speed", speed) == speed and all(
        float(f["speed"]) == speed and f["paused"] == "0" and f["generation"] == window[0]["generation"]
        and f["scene"] == meta["scene"] and int(f["count"]) == meta["count"] for f in frames
    ), "unstable configuration")
    submit = [int(x["submit_ns"]) for x in window]
    elapsed = submit[-1] - submit[0]
    ticks = int(window[-1]["tick"]) - int(window[0]["tick"])
    step_ns = meta.get("fixedStepNS", 20_000_000)
    require(step_ns == 20_000_000, "unexpected simulation step")
    expected = elapsed * speed / step_ns
    # Count adjacent submissions, even when a drawable was not presented.
    same = sum(int(f["steps"]) == 0 for f in window[1:])
    stamps = list(valid_presentations(window, shown).values())
    dropped = None
    if window[0].get("dropped") and window[-1].get("dropped"):
        dropped = int(window[-1]["dropped"]) - int(window[0]["dropped"])
    return dict(generation=int(window[0]["generation"]), speed=speed, window_frames=len(window),
                submitted=timing(submit), tick_delta=ticks, steps_per_s=ticks*1e9/elapsed,
                same_tick_pairs=same, changed_tick_pairs=len(window)-1-same, dropped=dropped,
                max_pending_ns=max(int(x["pending_ns"]) for x in window),
                expected_steps=expected, expected_minus_actual=expected-ticks,
                visible=all(x["visible"] == "1" for x in window), valid_stamps=len(stamps),
                presented_coverage=len(stamps)/len(window),
                presented=timing(stamps) if len(stamps) == len(window) else None)


def latency_ms(values):
    samples = sorted(value for value in values if value is not None)
    n = len(samples)
    return dict(n=n, p50=samples[math.ceil(.5*n)-1] if n else None,
                p95=samples[math.ceil(.95*n)-1] if n else None, peak=samples[-1] if n else None)


def command_feedback(events, frames, shown, instrumented):
    # R4 has intents and receipts, but neither apply duration nor explicit display evidence.
    intents, receipts, first = {}, {}, {}
    valid = valid_presentations(frames, shown)
    for event in events:
        kind = event["kind"]
        if kind not in ("intent", "receipt", "feedback"):
            continue
        key = event["id"]
        if kind == "intent":
            require(key not in intents, f"duplicate intent {key}")
            intents[key] = event
            continue
        require(key in intents, f"unknown intent {key}")
        intent = intents[key]
        generation = intent.get("generation")
        if generation is not None:
            require(event.get("generation", generation) == generation, f"stale {kind} {key}")
        if kind == "receipt":
            require(key not in receipts and event["ns"] >= intent["ns"], f"invalid receipt {key}")
            if event.get("applyNS") is not None:
                instrumented = True
                require(event["applyNS"] >= 0, f"negative apply duration {key}")
            receipts[key] = event
            continue

        instrumented = True
        frame = event["frame"]
        callback = shown.get(frame)
        stamp = event["presented_ns"]
        require(key in receipts and callback and str(event["drawable_id"]) == callback["drawable_id"]
                == frames[frame-1]["drawable_id"] and stamp == int(callback["presented_ns"]),
                f"feedback {key} does not match drawable at frame {frame}")
        require(generation is None or int(frames[frame-1]["generation"]) == generation,
                f"feedback {key} from another generation")
        if frame not in valid:
            continue
        require(receipts[key]["ns"] <= int(frames[frame-1]["submit_ns"]), f"feedback before receipt {key}")
        if key not in first or stamp < first[key]["presented_ns"]:
            first[key] = event

    samples = []
    for key, intent in intents.items():
        receipt = receipts.get(key)
        feedback = first.get(key)
        apply_ns = receipt.get("applyNS") if receipt else None
        samples.append(dict(
            id=key, generation=intent.get("generation"), action=intent.get("action"),
            accepted=receipt["ok"] if receipt else None, affected=receipt["affected"] if receipt else None,
            frame=feedback["frame"] if feedback else None,
            intent_to_receipt=(receipt["ns"] - intent["ns"]) / 1e6 if receipt else None,
            apply=apply_ns / 1e6 if apply_ns is not None else None,
            receipt_to_presented=(feedback["presented_ns"] - receipt["ns"]) / 1e6 if feedback else None,
            intent_to_presented=(feedback["presented_ns"] - intent["ns"]) / 1e6 if feedback else None))
    intervals = ("intent_to_receipt", "apply", "receipt_to_presented", "intent_to_presented")
    stats = {name: latency_ms(s[name] for s in samples) for name in intervals}
    return dict(intents=len(intents), instrumented=instrumented,
                missing_receipt=[k for k in intents if k not in receipts],
                missing_feedback=[k for k in intents if k not in first] if instrumented else None,
                latency_ms=stats, samples_ms=samples)


def single_step(events, frames):
    observed = None
    for event in events:
        if event["kind"] != "action-after" or event["action"] != "step":
            continue
        # Actions follow the last submitted frame; the new snapshot can arrive much later.
        observed = False
        ticks = []
        for row in frames[event["frame"]:]:
            if row["paused"] != "1" or int(row["generation"]) != event["generation"]:
                break
            ticks.append(int(row["tick"]) - event["tick"])
        if ticks and min(ticks) >= 0 and max(ticks) == 1:
            return True
    return observed


def check(folder):
    meta = json.loads((folder/"meta.json").read_text())
    result = json.loads((folder/"result.json").read_text())
    events = [json.loads(row) for row in (folder/"events.jsonl").read_text().splitlines()]
    frames = read_table(folder,"frames")
    gpu = read_table(folder,"gpu")
    shown = read_table(folder,"presented")
    require(result["status"]=="complete" and meta["backend"]=="Metal", "incomplete run or not Metal")
    source = meta["input"]
    require(source in ("none", SMOKE, EXERCISE), "unrecognized input mode")
    if "targetFPS" in meta:
        hz = meta["screenMaxHz"]
        require(meta["targetFPS"] == (hz if hz > 0 else 60), "refresh target does not match display")
    if "framebufferOnly" in meta:
        require(meta["framebufferOnly"] == (source != SMOKE), "unexpected drawable readback mode")
    require(frames and len(frames)==meta["requestedFrames"]==result["submissions"],"submission count")
    require(len(gpu)==len(frames) and sorted(int(g["frame"]) for g in gpu)==list(range(1,len(frames)+1))
            and all(int(g["status"])==4 for g in gpu), "Metal command failure")
    require(not meta["key"] and all(not int(x["key"]) for x in frames),"test acquired key input")
    prev = None
    drops = {}
    for i, row in enumerate(frames,1):
        require(int(row["frame"])==i and int(row["steps"]) in range(9),f"bad frame {i}")
        diff = int(row["tick"])
        generation = row["generation"]
        if prev and prev["generation"] == generation:
            diff -= int(prev["tick"])
            require(int(prev["submit_ns"]) < int(row["submit_ns"]), "submission clock")
        else:
            require(generation not in drops, "reused generation")
        require(diff==int(row["steps"]),f"unaccounted ticks at {i}")
        dropped = int(row["dropped"]) if row.get("dropped") else None
        if dropped is not None:
            require(dropped >= 0 and (drops.get(generation) is None or dropped >= drops[generation]),
                    f"drop counter regressed at {i}")
        drops[generation] = dropped
        prev = row
    total = sum(drops.values()) if None not in drops.values() else None
    for counter in (frames[-1].get("dropped_total"), result.get("dropped_total")):
        if counter not in (None, "") and total is not None:
            require(int(counter) == total, "inconsistent cumulative drop count")
    by_id = {int(x["frame"]): x for x in shown}
    require(len(by_id)==len(shown), "duplicate drawable callback")
    require(all(1 <= i <= len(frames) for i in by_id), "unknown drawable frame")
    summary = dict(scene=meta["scene"], count=meta["count"], source=source,
                   device=meta["device"], size=[meta["width"],meta["height"]], frames=len(frames),
                   callbacks=len(shown),missing=len(frames)-len(shown),key=meta["key"],
                   dropped_by_generation=drops, dropped_total=total, steady_sample=False)
    if source == "none":
        interactive = {"intent", "receipt", "feedback", "action-before", "action-after",
                       "capture", "zoom", "key-down", "key-up", "pan-end"}
        require(not any(x["kind"] in interactive for x in events), "interactive events in benchmark")
        summary.update(benchmark(meta, frames, by_id))
        # Report measured timings even for runs with stalls; never certify them as clean.
        summary["steady_sample"] = (summary["presented"] is not None and summary["dropped"] == 0
                                    and result.get("missingDrawables") == 0
                                    and not summary["submitted"]["over20"] and not summary["presented"]["over20"])
    else:
        captures=[x for x in events if x["kind"]=="capture"]
        summary["captures"]=[c["file"] for c in captures]
        summary["scenes"]=[x["scene"] for x in events if x["kind"]=="world-ready"]
        summary["receipts"]=[(x["action"],x["ok"],x["affected"],x["tick"]) for x in events if x["kind"]=="receipt"]
        instrumented = source == EXERCISE or meta.get("wire") == 2
        summary["command_feedback"] = command_feedback(events, frames, by_id, instrumented)
        summary["single_step"] = single_step(events, frames)
        if source == EXERCISE:
            require(not captures and not result.get("captured") and not any(folder.glob("*.png")), "unexpected capture")
            require(summary["command_feedback"]["intents"], "no exercise commands")
            return summary
        for c in captures:
            require(1 <= c["frame"] <= len(frames), "bad capture frame")
            frame=frames[c["frame"]-1]
            require(c["hash"]==frame["state_hash"] and c["tick"]==int(frame["tick"])
                    and c["scene"]==frame["scene"], "capture not matched")
            with (folder/c["file"]).open("rb") as image:
                require(image.read(8)==b"\x89PNG\r\n\x1a\n","missing PNG")
        require(len(summary["scenes"])>=3 and summary["scenes"][0]==summary["scenes"][-1], "round trip")
        require(len(set(c["scene"] for c in captures))>=2, "missing scene capture")
        for name in ("move","select","attack","jam"):
            require(any(m==name and ok and n>0 for m,ok,n,_ in summary["receipts"]),name)
        require(summary["single_step"], "single-step")
    return summary


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    print(json.dumps(check(parser.parse_args().folder), ensure_ascii=False,indent=2))
