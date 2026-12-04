"""Paired native OAK-D replay, with one model per isolated CPU process."""
import argparse
from collections import Counter
import ctypes as ct
from ctypes import wintypes as wt
import hashlib
import json
from pathlib import Path
import sys
from time import perf_counter_ns, process_time_ns

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import cv2
import numpy as np
import onnxruntime as ort
from benchmark_live_oakd_methods import (BENCH, JOINT_MIN_SCORE, MIN_DEPTH_SUPPORT,
                                          WEIGHTS, WEIGHTS_SHA256, OakdMlp,
                                          box_overlap, packet, predict_pose)

CASES = ("frontal_near_2m7", "frontal_3m", "oblique_3m", "frontal_far_4m5")
HASHES = {
    "n": "eac0a6aaac4e0a4cd73c5066585d7b76ae2f36de888f0ed26f767b28362420f9",
    "x": "29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d",
}


class ProcessMemory(ct.Structure):
    _fields_ = [("size", wt.DWORD), ("faults", wt.DWORD)] + [
        (field, ct.c_size_t) for field in (
            "peak_rss", "rss", "peak_paged_pool", "paged_pool", "peak_nonpaged_pool",
            "nonpaged_pool", "pagefile", "peak_pagefile", "private_bytes",
        )
    ]


get_current_process = ct.windll.kernel32.GetCurrentProcess
get_current_process.restype = wt.HANDLE
read_process_memory = ct.windll.psapi.GetProcessMemoryInfo
read_process_memory.argtypes = [wt.HANDLE, ct.POINTER(ProcessMemory), wt.DWORD]
read_process_memory.restype = wt.BOOL


def memory():
    stats = ProcessMemory()
    stats.size = ct.sizeof(stats)
    if not read_process_memory(get_current_process(), ct.byref(stats), stats.size):
        raise OSError("GetProcessMemoryInfo failed")
    return stats.rss, stats.peak_rss, stats.private_bytes


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def fixtures():
    results = []
    for case in CASES:
        directory = BENCH / "captures" / case
        manifest = directory / "frames.jsonl"
        archived = json.loads((BENCH / "analysis" / f"{case}.json").read_text(encoding="utf-8"))
        assert Path(archived["manifest"]).resolve() == manifest.resolve()
        assert archived["pose_sha256"] == HASHES["x"] and archived["mlp_sha256"] == WEIGHTS_SHA256
        rows = [json.loads(line) for line in manifest.read_text(encoding="utf-8-sig").splitlines()]
        assert len(rows) == len(archived["frames"]) == len({r["timestamp_ns"] for r in rows}) == 24
        for row, previous in zip(rows, archived["frames"], strict=True):
            assert row["timestamp_ns"] == row["gazebo_pose_timestamp_ns"] == previous["timestamp_ns"]
            assert row["episode_id"] == previous["episode_id"]
            results.append((case, directory, row, previous))
    return results


def localize(model, detection, depth, intrinsics, rotation, offset):
    observed = [(i, u, v, conf) for i, (u, v, conf) in enumerate(detection["keypoints_uvc"], 1)
                if conf >= JOINT_MIN_SCORE]
    try:
        xy, count = model.predict(observed, depth, intrinsics, rotation, offset)
    except ValueError:
        return dict(status="unusable_pose", valid_joint_depths=0, tracker_depth_support=False)
    optical = rotation.T @ (np.array([*xy, 0.]) - offset)
    if not count or not np.isfinite(optical).all() or optical[2] <= 0:
        return dict(status="no_joint_depth" if not count else "invalid_projected_target",
                    valid_joint_depths=count, tracker_depth_support=False)
    return dict(status="valid", xy_m=xy.tolist(), valid_joint_depths=count,
                tracker_depth_support=bool(count / 17 >= MIN_DEPTH_SUPPORT))


def infer(engine, model, observation):
    _, image, depth, intrinsics, rotation, offset = observation
    dets = predict_pose(engine, image)
    estimates = [localize(model, det, depth, intrinsics, rotation, offset) for det in dets]
    return dets, estimates


def compare_target(dets, estimates, box, xy):
    if not dets:
        return dict(status="no_person_detection", detected=False, tracker_depth_support=False)
    scores = [box_overlap(box, np.asarray(d["bbox_xyxy"])) for d in dets]
    picked = int(np.argmax(scores))
    if scores[picked] < .25:
        return dict(status="no_detection_matched_to_actor", detected=False,
                    tracker_depth_support=False, target_iou=scores[picked])
    res = dict(estimates[picked], detected=True, target_iou=scores[picked],
               box_confidence=dets[picked]["score"])
    if res["status"] == "valid":
        delta = 100 * (np.asarray(res["xy_m"]) - xy)
        res.update(x_error_cm=float(delta[0]), y_error_cm=float(delta[1]),
                   xy_error_cm=float(np.linalg.norm(delta)))
    return res


def run(label):
    model_path = ROOT.parent / "treerobot-CV/downloads/phase2/models" / f"yolo26{label}-pose.onnx"
    assert digest(model_path) == HASHES[label] and digest(WEIGHTS) == WEIGHTS_SHA256
    items = fixtures()
    cv2.setNumThreads(1)
    before_model = memory()
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    engine = ort.InferenceSession(str(model_path), sess_options=options, providers=["CPUExecutionProvider"])
    assert engine.get_providers() == ["CPUExecutionProvider"]
    assert engine.get_inputs()[0].shape == [1, 3, 640, 640]
    assert engine.get_outputs()[0].shape == [1, 56, 8400]
    assert engine.get_modelmeta().custom_metadata_map["end2end"] == "False"
    model = OakdMlp(WEIGHTS)
    _, directory, row, _ = items[0]
    for width in (320, 640):
        warm = packet(directory, row, width)
        for _ in range(4):
            infer(engine, model, warm)
    del warm
    warmed = memory()
    outfile = HERE / f"pose26{label}_frames.jsonl"
    records = []
    with outfile.open("w", encoding="utf-8", buffering=1) as log:
        for i, (case, directory, row, previous) in enumerate(items, 1):
            for width in (320, 640):
                start_io = perf_counter_ns()
                sample = packet(directory, row, width)
                after_io = perf_counter_ns()
                cpu_start = process_time_ns()
                start = perf_counter_ns()
                dets = predict_pose(engine, sample[1])
                detected = perf_counter_ns()
                estimates = [localize(model, det, *sample[2:]) for det in dets]
                end = perf_counter_ns()
                cpu_end = process_time_ns()
                rss, peak_rss, private = memory()
                reference = previous["methods"][f"mlp_{width}"]
                assert Path(reference["image_path"]).resolve() == sample[0].resolve()
                result = compare_target(dets, estimates, np.asarray(reference["asset_projected_bbox_px"]),
                                        np.asarray(previous["base_link_mesh_center_m"][:2]))
                if label == "x":
                    assert reference["status"] == result["status"]
                    assert bool(reference["tracker_depth_support"]) == result["tracker_depth_support"]
                    np.testing.assert_allclose(result["xy_m"], reference["xy_m"], atol=5e-5, rtol=0)
                rec = dict(case=case, timestamp_ns=row["timestamp_ns"], episode_id=row["episode_id"],
                           width=width, height=width * 3 // 4, **result,
                           candidate_boxes=len(dets), pipeline_ns=end-start,
                           detector_ns=detected-start, localization_ns=end-detected,
                           cpu_ns=cpu_end-cpu_start, input_load_ns=after_io-start_io,
                           working_set_bytes=rss, peak_working_set_bytes=peak_rss, private_bytes=private)
                log.write(json.dumps(rec, allow_nan=False) + "\n")
                records.append(rec)
                del sample, dets, estimates
            if i % 12 == 0:
                print(f"YOLO26{label}-Pose: {i}/96 pairs", flush=True)
    report = dict(model=f"YOLO26{label}-Pose", model_sha256=HASHES[label], weight_sha256=WEIGHTS_SHA256,
                  provider=engine.get_providers(), ort_version=ort.__version__, opencv_version=cv2.__version__,
                  intra_op_threads=2, inter_op_threads=1, opencv_threads=1, model_size_bytes=model_path.stat().st_size,
                  windows_memory_before_model_bytes=before_model, windows_memory_after_warmup_bytes=warmed,
                  windows_memory_at_completion_bytes=memory(), records=len(records),
                  statuses=dict(Counter(row["status"] for row in records)))
    (HERE / f"pose26{label}_run.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(report, flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("model", choices=HASHES)
    run(cli.parse_args().model)

