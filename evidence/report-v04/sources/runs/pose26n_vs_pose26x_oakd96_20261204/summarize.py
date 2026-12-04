"""Summarise frame-matched accuracy, coverage and CPU replay costs."""
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MODELS = ("x", "n")
LABELS = {"x": "YOLO26x-Pose", "n": "YOLO26n-Pose"}
MIB = 1024**2


def rows(model):
    source = HERE / f"pose26{model}_frames.jsonl"
    indexed = {}
    for line in source.read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        key = row["case"], row["timestamp_ns"], row["width"], row["episode_id"]
        assert key not in indexed
        indexed[key] = row
    assert len(indexed) == 192
    return indexed


def stat(items, paired):
    wall = sum(r["pipeline_ns"] for r in items) / 1e9
    cpu = sum(r["cpu_ns"] for r in items) / 1e9
    io = sum(r["input_load_ns"] for r in items) / 1e9
    n = len(items)
    errors = np.array([r["xy_error_cm"] for r in paired])
    columns = np.array([[r["x_error_cm"], r["y_error_cm"]] for r in paired])
    valid = sum(r["status"] == "valid" for r in items)
    support = sum(r["tracker_depth_support"] for r in items)
    missed = sum(not r["detected"] for r in items)
    result = dict(frames=n, detector_misses=missed, detector_miss_rate=missed/n, usable_xy=valid,
                  tracker_depth_gate=support, statuses=dict(Counter(r["status"] for r in items)),
                  pipeline_wall_s=wall, pipeline_cpu_s=cpu, load_wall_s=io,
                  cpu_ms_per_frame=cpu*1e3/n, cpu_mean_core_equivalents=cpu/wall,
                  detector_ms_median=float(np.median([r["detector_ns"] for r in items])/1e6),
                  pipeline_ms_median=float(np.median([r["pipeline_ns"] for r in items])/1e6),
                  valid_xy_fps=valid/wall, tracker_gate_fps=support/wall,
                  tracker_gate_fps_including_archive_load=support/(wall+io),
                  sampled_max_rss_mib=max(r["working_set_bytes"] for r in items)/MIB,
                  sampled_max_private_mib=max(r["private_bytes"] for r in items)/MIB,
                  paired_frames=len(paired))
    if paired:
        result.update(x_mae_cm=float(np.abs(columns[:, 0]).mean()), y_mae_cm=float(np.abs(columns[:, 1]).mean()),
                      mean_xy_cm=float(errors.mean()), p95_xy_cm=float(np.quantile(errors, .95)))
    return result


def main():
    data = {name: rows(name) for name in MODELS}
    keys = list(data["x"])
    assert set(keys) == set(data["n"])
    groups = {}
    for width in (320, 640):
        same_width = [key for key in keys if key[2] == width]
        assert len(same_width) == 96
        groups[str(width)] = {"all": same_width}
        for case in dict.fromkeys(key[0] for key in same_width):
            groups[str(width)][case] = [key for key in same_width if key[0] == case]
            assert len(groups[str(width)][case]) == 24
    result = {"criteria": {"target": "YOLO person box score >=.25 and IoU with original mesh projection >=.25",
                          "paired": "Error on exact common frames with finite valid base XY for both",
                          "tracker_gate": "Depth support matches the team tracker threshold, before ROS tracking",
                          "throughput": "Recorded frame replay on Windows CPU, preprocessing, detection and MLP, no ROS graph and no I/O in primary rates",
                          "memory": "Windows process peak working set includes session load and warmup; sampled RSS is from after each timed frame",
                          "units": "CPU active seconds across process threads; one core-equivalent is 100% of one logical core"},
              "runs": {name: json.loads((HERE/f"pose26{name}_run.json").read_text()) for name in MODELS},
              "cells": {}}
    for width, subgroups in groups.items():
        result["cells"][width] = {}
        for group, selected in subgroups.items():
            common = [key for key in selected if all(data[m][key]["status"] == "valid" for m in MODELS)]
            result["cells"][width][group] = {m: stat([data[m][k] for k in selected], [data[m][k] for k in common])
                                             for m in MODELS}
    for model, info in result["runs"].items():
        info["peak_rss_mib"] = info["windows_memory_at_completion_bytes"][1]/MIB
    deltas = result["cells"]
    for width in ("320", "640"):
        t = deltas[width]["all"]
        print(width, json.dumps(t))
        for case, res in deltas[width].items():
            if case != "all":
                print(width, case, {k: round(v["mean_xy_cm"], 3) for k, v in res.items()})
    peak = {name: result["runs"][name]["peak_rss_mib"] for name in MODELS}
    print("Process peak RSS MiB", peak)
    (HERE / "comparison_summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    fields = ("status", "detected", "tracker_depth_support", "valid_joint_depths", "x_error_cm",
              "y_error_cm", "xy_error_cm", "detector_ns", "localization_ns", "pipeline_ns", "cpu_ns",
              "working_set_bytes", "target_iou")
    with (HERE / "paired_frames.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["case", "timestamp_ns", "native_width", "episode_id",
                         *[f"pose26{m}_{field}" for m in MODELS for field in fields]])
        for key in keys:
            writer.writerow([*key, *[data[m][key].get(field, "") for m in MODELS for field in fields]])


if __name__ == "__main__":
    main()

