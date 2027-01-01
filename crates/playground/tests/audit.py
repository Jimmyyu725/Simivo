"""Summarize the native app's logs. A present request alone is not a displayed frame."""
import argparse
import csv
import json
import math
from pathlib import Path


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


def check(folder):
    meta = json.loads((folder/"meta.json").read_text())
    result = json.loads((folder/"result.json").read_text())
    events = [json.loads(row) for row in (folder/"events.jsonl").read_text().splitlines()]
    frames = read_table(folder,"frames")
    gpu = read_table(folder,"gpu")
    shown = read_table(folder,"presented")
    require(result["status"]=="complete" and meta["backend"]=="Metal", "incomplete run or not Metal")
    if "targetFPS" in meta:
        hz = meta["screenMaxHz"]
        require(meta["targetFPS"] == (hz if hz > 0 else 60), "refresh target does not match display")
        require(meta["framebufferOnly"] == (meta["input"] == "none"), "unexpected drawable readback mode")
    require(len(frames)==meta["requestedFrames"]==result["submissions"],"submission count")
    require(len(gpu)==len(frames) and sorted(int(g["frame"]) for g in gpu)==list(range(1,len(frames)+1))
            and all(int(g["status"])==4 for g in gpu), "Metal command failure")
    require(not meta["key"] and all(not int(x["key"]) for x in frames),"test acquired key input")
    prev = None
    for i, row in enumerate(frames,1):
        require(int(row["frame"])==i and int(row["steps"]) in range(9),f"bad frame {i}")
        diff = int(row["tick"])
        if prev and prev["generation"]==row["generation"]:
            diff -= int(prev["tick"])
            require(int(prev["submit_ns"]) < int(row["submit_ns"]), "submission clock")
        require(diff==int(row["steps"]),f"unaccounted ticks at {i}")
        prev = row
    by_id = {int(x["frame"]): x for x in shown}
    require(len(by_id)==len(shown), "duplicate drawable callback")
    summary = dict(scene=meta["scene"], count=meta["count"], source=meta["input"],
                   device=meta["device"], size=[meta["width"],meta["height"]], frames=len(frames),
                   callbacks=len(shown),missing=len(frames)-len(shown),key=meta["key"])
    if meta["input"]=="none":
        window=frames[60:]
        require(len(window)>=301, "need 301 timestamps after warmup")
        require(all(f["speed"] in ("1","1.0") and f["paused"]=="0" and f["generation"]==window[0]["generation"]
                    and f["scene"]==meta["scene"] and int(f["count"])==meta["count"] for f in window),"unstable configuration")
        submit=[int(x["submit_ns"]) for x in window]
        summary["submitted"]=timing(submit)
        summary["tick_delta"]=int(window[-1]["tick"])-int(window[0]["tick"])
        summary["steps_per_s"]=summary["tick_delta"]*1e9/(submit[-1]-submit[0])
        summary["dropped"]=int(window[-1]["dropped"])-int(window[0]["dropped"])
        summary["max_pending_ns"]=max(int(x["pending_ns"]) for x in window)
        summary["expected_minus_actual"]=(submit[-1]-submit[0])/2e7-summary["tick_delta"]
        summary["visible"]=all(int(x["visible"])==1 for x in window)
        timestamps=[]
        for row in window:
            d=by_id.get(int(row["frame"]))
            if d and d["drawable_id"]==row["drawable_id"] and int(d["presented_ns"])>0:
                timestamps.append(int(d["presented_ns"]))
        summary["valid_stamps"]=len(timestamps)
        if len(timestamps)==len(window) and summary["visible"] and all(b>a for a,b in zip(timestamps,timestamps[1:])):
            summary["presented"]=timing(timestamps)
        else:
            summary["presented"]=None
    else:
        captures=[x for x in events if x["kind"]=="capture"]
        for c in captures:
            frame=frames[c["frame"]-1]
            require(c["hash"]==frame["state_hash"] and c["tick"]==int(frame["tick"]),"capture not matched")
            require((folder/c["file"]).read_bytes()[:8]==b"\x89PNG\r\n\x1a\n","missing PNG")
        summary["captures"]=[c["file"] for c in captures]
        summary["scenes"]=[x["scene"] for x in events if x["kind"]=="world-ready"]
        summary["receipts"]=[(x["action"],x["ok"],x["affected"],x["tick"]) for x in events if x["kind"]=="receipt"]
        require(len(summary["scenes"])>=3 and summary["scenes"][0]==summary["scenes"][-1], "round trip")
        require(len(set(c["scene"] for c in captures))>=2, "missing scene capture")
        for name in ("move","select","attack","jam"):
            require(any(m==name and ok and n>0 for m,ok,n,_ in summary["receipts"]),name)
        paused = [int(x["tick"]) for x in frames[52:77] if x["paused"]=="1"]
        require(len(paused)>12 and max(paused)-min(paused)==1, "single-step")
    return summary


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    print(json.dumps(check(parser.parse_args().folder), ensure_ascii=False,indent=2))
