"""Train near-range 119-D CV4 variants with frozen earlier holdouts."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import numpy as np
import torch
from torch.utils.data import TensorDataset

HERE = Path(__file__).resolve().parent
RUNS = HERE.parent
PREVIOUS = RUNS / "main_oakd_119_balanced360_640_20261203/training_seed44"
sys.path.insert(0, str(PREVIOUS))
from evaluate_balanced119 import (
    MODELS, MODEL_SHA256, OLD_DATA, WALL_RUN, balanced_test, check_raw_packets,
    compare, frozen_test, infer, native_checkpoint, read_json, sha256,
)
from fit_dense_oakd import CHANNELS, COCO, EPOCHS, LUCAS_HASH, LUCAS_WEIGHT, NEAR_M, NORMALIZER_KEYS, SEED, WIDTH
from fit_dense_oakd import fit, fit_scaler, load_estimator, spatial_neighborhoods, write_checkpoint
from train_balanced119 import load_grid, tensors

TARGET_M = 1.3
BASELINE = "balanced_near_weighted"
CANDIDATES = ("CV4-N01", "CV4-N02")
DATA_COLUMNS = ("features", "uv_valid", "ground_truth_xy", "camera_forward_m")
REFERENCE_LABELS = ("previous_all640", "balanced_uniform", BASELINE, "cv4_stereo44", "cv4_stereo42")


def save_json(path, contents):
    pending = path.with_suffix(".pending")
    pending.write_text(json.dumps(contents, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    pending.replace(path)


def read_near(path, grid):
    required = (*DATA_COLUMNS, "usable", "episode_id", "split", "split_group", "split_neighborhood",
                "body_yaw_deg", "bearing_deg", "native_camera_width", "native_camera_height", "pose_model_sha256")
    with np.load(path, allow_pickle=False) as saved:
        data = {key: saved[key] for key in required}
        if "channels" in saved.files and tuple(saved["channels"]) != CHANNELS:
            raise ValueError("Near feature channels changed")
        if "coco_order" in saved.files and tuple(saved["coco_order"]) != COCO:
            raise ValueError("Near COCO keypoint order changed")
    n = len(data["episode_id"])
    if not 900 <= n <= 1056 or len(set(data["episode_id"])) != n or set(data["split"]) != {"train"}:
        raise ValueError("Expected about 1,000 unique audited training poses")
    if not np.isin(data["body_yaw_deg"], np.arange(360)).all():
        raise ValueError("Invalid integer body heading in near supplement")
    if ((int(data["native_camera_width"]), int(data["native_camera_height"])) != (640, 480)
            or data["pose_model_sha256"].item() != MODEL_SHA256):
        raise ValueError("Near captures have different camera size or pose model")
    if (not np.all((data["camera_forward_m"] >= .65) & (data["camera_forward_m"] < TARGET_M))
            or not np.all(np.linalg.norm(data["ground_truth_xy"], axis=1) < TARGET_M)):
        raise ValueError("Supplement contains a pose outside the near range")
    if any(not np.isfinite(data[key]).all() for key in DATA_COLUMNS):
        raise ValueError("Invalid feature, target, or distance in supplement")
    if (data["features"].shape != (n, WIDTH) or data["uv_valid"].shape != (n, 17)
            or data["ground_truth_xy"].shape != (n, 2)
            or not np.isin(data["usable"], (0, 1)).all() or not np.isin(data["uv_valid"], (0, 1)).all()):
        raise ValueError("Near feature array shape or validity changed")
    depth, valid = data["features"][:, 3::7], data["features"][:, 6::7]
    if ((depth < 0).any() or (depth > 15).any() or not np.isin(valid, (0, 1)).all()
            or not np.array_equal(depth > 0, valid == 1) or (valid > data["uv_valid"]).any()):
        raise ValueError("Near features violate positive depth encoding")
    actual_regions = spatial_neighborhoods(data["camera_forward_m"], data["bearing_deg"])
    np.testing.assert_array_equal(actual_regions, data["split_neighborhood"])
    grid_holdout = set(grid["split_neighborhood"][grid["split"] != "train"])
    with np.load(OLD_DATA, allow_pickle=False) as prior:
        train_regions = set(prior["split_neighborhood"][prior["split"] == "train"])
        prior_holdout = set(prior["split_neighborhood"][prior["split"] != "train"])
    if set(actual_regions) - train_regions or set(actual_regions) & (grid_holdout | prior_holdout):
        raise ValueError("Near supplement overlaps a frozen evaluation neighborhood")
    if (set(data["episode_id"]) & (set(grid["source_episode_id"]) | set(grid["episode_id"]))
            or not data["usable"].any()):
        raise ValueError("Near supplement reuses a scene ID or has no usable pose")
    data["usable"] = data["usable"].astype(bool)
    return data


def train_models():
    grid_path, grid = load_grid()
    near_path = HERE / "near_features_640.npz"
    near = read_near(near_path, grid)
    base_report = read_json(PREVIOUS / "balanced119_fit.json")
    if base_report["data_sha256"] != sha256(grid_path):
        raise ValueError("Base training data changed")
    train = (grid["split"] == "train") & grid["usable"]
    valid = (grid["split"] == "validation") & grid["usable"]
    x = grid["camera_forward_m"]
    wide = train & (x >= NEAR_M)
    mid = train & (x >= TARGET_M) & (x < NEAR_M)
    close = train & (x < TARGET_M)
    grid_parts = [np.flatnonzero(mask) for mask in (wide, mid, close)]
    supplement = near["usable"]
    training = {name: np.concatenate([grid[name][idx] for idx in grid_parts] + [near[name][supplement]], axis=0)
                for name in DATA_COLUMNS}
    counts = (int(wide.sum()), int(mid.sum()), int(close.sum() + supplement.sum()))
    if sum(counts) != len(training["features"]):
        raise ValueError("Unexpected count after supplement merge")
    prior_draws = base_report["candidates"]["near_weighted"]["epoch_draws"]
    close_draws = round(prior_draws["near"] * int(close.sum()) / int((mid | close).sum()))
    schedules = {
        CANDIDATES[0]: (prior_draws["wide"], prior_draws["near"] - close_draws, close_draws),
        CANDIDATES[1]: (prior_draws["wide"], prior_draws["near"] - 1600, 1600),
    }
    scaler = fit_scaler(training["features"], training["uv_valid"].astype(bool))
    training["uv_valid"] = training["uv_valid"].astype(bool)
    train_ds = TensorDataset(*tensors(training, np.arange(sum(counts)), scaler))
    validation = tensors(grid, np.flatnonzero(valid), scaler)
    audit = read_json(HERE / "near_feature_audit.json")
    manifest = Path(audit["capture_manifest"])
    captured = len(near["episode_id"])
    if not manifest.resolve().is_relative_to(HERE.resolve()):
        raise ValueError("Supplement manifest must belong to this run")
    if audit["manifest_sha256"] != sha256(manifest) or audit["dataset_sha256"] != sha256(near_path):
        raise ValueError("Supplement does not match the verified raw captures")
    print(f"Verified {captured:,} captured poses and {int(supplement.sum()):,} usable supplements.", flush=True)
    report = {
        "seed": SEED, "native_rgbd_resolution": [640, 480], "pose_sha256": MODEL_SHA256,
        "training_counts": {"existing_usable_lt1_3m": int(close.sum()), "new_captured": captured,
                            "new_usable": int(supplement.sum()), "training_usable_total": sum(counts),
                            "by_distance_wide_mid_near": counts, "validation_usable": int(valid.sum()),
                            "validation_usable_lt1_3m": int((valid & (x < TARGET_M)).sum())},
        "new_raw_headings": dict(sorted(Counter(map(int, near["body_yaw_deg"])).items())),
        "new_usable_headings": dict(sorted(Counter(map(int, near["body_yaw_deg"][supplement])).items())),
        "new_train_regions": sorted(set(near["split_neighborhood"])), "grid_sha256": sha256(grid_path),
        "supplement_sha256": sha256(near_path), "supplement_raw_manifest_sha256": sha256(manifest),
        "variants": {},
    }
    for name, quota in schedules.items():
        print(f"{name}: existing + new sources {counts}; per epoch {quota}", flush=True)
        model, fit_info = fit(train_ds, validation, counts, quota, EPOCHS, HERE / f"{name}_loss.jsonl")
        weight = HERE / f"{name}.pt"
        write_checkpoint(weight, model, scaler, validation[0][:16])
        report["variants"][name] = dict(quotas=quota, model_id=name, fit=fit_info,
                                        checkpoint=str(weight), sha256=sha256(weight))
    report["selected_by_validation"] = min(report["variants"],
                                            key=lambda name: report["variants"][name]["fit"]["validation_huber"])
    save_json(HERE / "near_fit.json", report)
    return report


def checkpoints(fitted):
    base = read_json(PREVIOUS / "balanced119_fit.json")
    for label in ("uniform", "near_weighted"):
        if sha256(MODELS[f"balanced_{label}"]) != base["candidates"][label]["sha256"]:
            raise ValueError(f"Earlier {label} checkpoint changed")
    files = dict(MODELS)
    if fitted:
        files.update({name: Path(metadata["checkpoint"]) for name, metadata in fitted["variants"].items()})
        for name, metadata in fitted["variants"].items():
            if sha256(files[name]) != metadata["sha256"]:
                raise ValueError(f"Near checkpoint changed: {name}")
    models = {label: native_checkpoint(path) for label, path in files.items()}
    if sha256(LUCAS_WEIGHT) != LUCAS_HASH:
        raise ValueError("Published CV4-44 weight changed")
    for name, weight in (("cv4_stereo44", LUCAS_WEIGHT), ("cv4_stereo42", LUCAS_WEIGHT.with_name("learned_42.pt"))):
        model, scaler = load_estimator(weight)
        models[name] = model, tuple(scaler[key].numpy() for key in NORMALIZER_KEYS), False
        files[name] = weight
    return models, files


def benchmark(fitted):
    original, assignment_hash, original_audit = frozen_test()
    camera = check_raw_packets(original)
    grid, audit = balanced_test(original, camera)
    original["source_capture"] = np.repeat("original_clean_replay", len(original["episode_id"]))
    for key in ("image_path", "depth_packet"):
        original[key] = np.asarray([str((WALL_RUN / value).resolve()) for value in original[key]])
    models, files = checkpoints(fitted)
    previous = read_json(PREVIOUS / "balanced119_test_metrics.json")
    report = {"metrics": {}, "models": {name: dict(path=str(path), sha256=sha256(path)) for name, path in files.items()},
              "original_assignment_sha256": assignment_hash, "original_dataset_sha256": original_audit["dataset_sha256"],
              "expanded_dataset_sha256": audit["feature_archive_sha256"],
              "selected_by_validation": fitted["selected_by_validation"] if fitted else None,
              "reference": "Full-body Gazebo mesh AABB centre in base_link on the frozen native 640x480 holdouts",
              "legacy_input": "CV4-42 and CV4-44 use their own normalisation on the same OAK-D pose observations"}
    output_name = "near_full" if fitted else "near_baselines"
    with (HERE / f"{output_name}_test_frames.csv").open("w", encoding="utf-8", newline="") as stream:
        key_fields = ("episode_id", "split_group", "split_neighborhood", "timestamp_ns", "status",
                      "camera_forward_m", "bearing_deg", "body_yaw_deg", "usable", "image_path", "depth_packet")
        writer = csv.writer(stream)
        writer.writerow(["dataset", *key_fields, "truth_x_m", "truth_y_m",
                         *[f"{name}_{key}" for name in models
                           for key in ("x_m", "y_m", "x_error_cm", "y_error_cm", "xy_error_cm")]])
        for ds, data in (("original_144", original), ("expanded_2880", grid)):
            scores, preds = compare(data, models)
            for model in (name for name in REFERENCE_LABELS if name in MODELS):
                for group in ("overall", "near_lt_1_3", "far_right_ge_4_8"):
                    expected = previous["metrics"][ds][group]["models"][model]["xy_mean_cm"]
                    np.testing.assert_allclose(scores[group]["models"][model]["xy_mean_cm"], expected, atol=1e-5, rtol=0)
            radial = np.linalg.norm(data["ground_truth_xy"], axis=1) < TARGET_M
            scores["ground_range_lt_1_3"] = compare(
                {name: column[radial] for name, column in data.items()}, models)[0]["overall"]
            dists = data["camera_forward_m"]
            for lo, hi in ((.65, .8), (.8, 1.), (1., 1.15), (1.15, 1.3), (1.3, 2.15)):
                idx = (dists >= lo) & (dists < hi)
                if idx.any():
                    scores[f"distance_{lo:g}_to_{hi:g}"] = compare(
                        {name: column[idx] for name, column in data.items()}, models)[0]["overall"]
            report["metrics"][ds] = scores
            for group in ("overall", "near_lt_1_3", "distance_0.65_to_0.8", "distance_0.8_to_1",
                          "distance_1_to_1.15", "distance_1.15_to_1.3", "distance_1.3_to_2.15", "ground_range_lt_1_3",
                          "far_right_ge_4_8", "left_edge", "right_edge"):
                if group in scores:
                    stat = scores[group]
                    nums = {name: round(value["xy_mean_cm"], 2)
                            for name, value in stat["models"].items() if "xy_mean_cm" in value}
                    print(ds, group, stat["paired"], "/", stat["frames"], nums, flush=True)
            truth = data["ground_truth_xy"]
            for i in range(len(truth)):
                row = [ds, *[data[key][i] for key in key_fields], *truth[i]]
                for name in models:
                    xy = preds[name][i]
                    error = 100 * (xy - truth[i])
                    row.extend([*xy, *error, np.linalg.norm(error)])
                writer.writerow(row)
    save_json(HERE / f"{output_name}_test_metrics.json", report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baselines", action="store_true", help="Score frozen existing weights while capture runs")
    args = parser.parse_args()
    torch.set_num_threads(2)
    benchmark(None if args.baselines else train_models())

