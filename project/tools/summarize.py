"""MINE. Aggregates results/ into 15_summary.txt and 15_summary.json (the numbers the video narrates).

    python3 tools/summarize.py ../results
"""
import json
import sys
from collections import Counter
from pathlib import Path

R = Path(sys.argv[1])
SCEN = "default clear reset ahead blocked blindspot stopped wall overtaker twin".split()


def eval_agg(path):
    rows = [json.loads(l)["totals"] for l in path.read_text().splitlines() if l.strip()]
    n = len(rows)
    s = lambda k: sum(r.get(k, 0) for r in rows)
    frames = s("frames")
    lines = Counter()
    for r in rows:
        lines.update({int(k): v for k, v in r["line_count_hist"].items()})
    return {
        "seeds": n,
        "frames": frames,
        "collision_events": s("collision_events"),
        "collision_frames": s("collision_frames"),
        "seeds_with_collision": sum(1 for r in rows if r["collision_events"] > 0),
        "pct_cruise": 100 * s("cruise") / frames,
        "pct_follow": 100 * s("follow") / frames,
        "pct_avoid": 100 * s("avoid") / frames,
        "pct_brake": 100 * s("brake") / frames,
        "mean_speed": sum(r["mean_speed"] for r in rows) / n,
        "lane_changes": s("lane_changes"),
        "flip_backs_30f": s("flip_backs_30f"),
        "visible": s("visible"),
        "detected": s("detected"),
        "missed": s("missed"),
        "missed_overlapping_another_car": s("missed_overlapping_another_car"),
        "recall_pct": 100 * s("detected") / max(1, s("visible")),
        "false_positives": s("false_positives"),
        "lane_judged": s("lane_judged"),
        "lane_wrong": s("lane_wrong"),
        "lanes_detected_frames": s("lanes_detected_frames"),
        "frames_with_4_lines_pct": 100 * lines.get(4, 0) / frames,
        "line_count_mode": lines.most_common(1)[0][0],
        "mean_perception_ms": sum(r["mean_perception_ms"] for r in rows) / n,
        "mean_frame_ms": sum(r["mean_frame_ms"] for r in rows) / n,
    }


def scen(tag, n):
    out = {}
    for s in SCEN:
        f = R / f"{n}_{tag}_scenarios" / s / "totals.json"
        if f.exists():
            out[s] = json.loads(f.read_text())
    return out


summary = {"eval": {}, "scenarios": {}, "stress": {}}
for tag, n in (("v1", "07"), ("v2", "12")):
    p = R / f"{n}_{tag}_eval_200.jsonl"
    if p.exists():
        summary["eval"][tag] = eval_agg(p)
summary["scenarios"]["v1"] = scen("v1", "06")
summary["scenarios"]["v2"] = scen("v2", "11")
for tag, f in (("v1", "08_v1_stress.json"), ("v2_attempt1", "10_v2_attempt1_stress.json"), ("v2", "13_v2_stress.json")):
    if (R / f).exists():
        summary["stress"][tag] = json.loads((R / f).read_text())
(R / "15_summary.json").write_text(json.dumps(summary, indent=1))

print("# MINE: aggregated from 06-14 by tools/summarize.py (full numbers in 15_summary.json)\n")
if summary["eval"]:
    print("200 seeds x 1800 frames            script (V1)     my V2")
    v1, v2 = summary["eval"].get("v1", {}), summary["eval"].get("v2", {})
    for k in ["collision_events", "collision_frames", "seeds_with_collision", "pct_cruise", "pct_follow", "pct_avoid",
              "pct_brake", "mean_speed", "lane_changes", "flip_backs_30f", "recall_pct", "missed",
              "missed_overlapping_another_car", "false_positives", "lane_wrong", "frames_with_4_lines_pct",
              "line_count_mode", "mean_perception_ms"]:
        f = lambda v: f"{v:12.3f}" if isinstance(v, float) else f"{v:12}"
        print(f"  {k:32}{f(v1.get(k, 0))}  {f(v2.get(k, 0))}")
print("\nscenarios (900 frames)  collision frames V1/V2, missed V1/V2, false+ V1/V2, mode V1 -> V2")
for s in SCEN:
    a, b = summary["scenarios"]["v1"].get(s), summary["scenarios"]["v2"].get(s)
    if not a or not b:
        continue
    top = lambda d: max(("cruise", "follow", "avoid", "brake"), key=lambda k: d.get(k, 0))
    print(f"  {s:10} {a['collision_frames']:4} / {b['collision_frames']:<4}  {a['missed']:4} / {b['missed']:<4}"
          f"  {a['false_positives']:4} / {b['false_positives']:<4}  {top(a)} -> {top(b)}")
print("\nstress test (900 frames each)       false+ V1 / V2a / V2   decision changed V1 / V2a / V2   lanes ok V1 / V2a / V2")
st = summary["stress"]
for i, p in enumerate(st.get("v1", [])):
    q = [st.get(t, [{}] * 99)[i] for t in ("v1", "v2_attempt1", "v2")]
    g = lambda k: " / ".join(f"{x.get(k, '-')}" for x in q)
    print(f"  {p['perturbation']:34} {g('false_positives'):18} {g('decision_changed'):18} {g('lanes_correct_frames')}")
    if p["perturbation"].startswith("red car"):
        print(f"  {'':34} cruise into the red car: {g('cruise_into_red_car')}")
