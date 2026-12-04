"""Train native 640x480 MLP-B on the balanced grid, with a near-weighted control."""

from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
import torch
from torch.utils.data import TensorDataset


HERE = Path(__file__).resolve().parent
GRID = HERE.parent
DENSE = GRID.parent / "main_oakd_119_dense20160_20261203"
sys.path.insert(0, str(DENSE))
from fit_dense_oakd import (
    BATCH_SIZE, CHANNELS, COCO, EPOCHS, HUBER_DELTA_M, NEAR_M, PATIENCE, SEED, WIDTH,
    exact_quotas, fit, fit_scaler, layout, sha256, write_checkpoint,
)


def load_grid():
    path = GRID / "balanced360_features_640.npz"
    keys = ("episode_id", "source_episode_id", "split", "split_neighborhood", "split_group",
            "requested_center_xy", "camera_forward_m", "bearing_deg", "body_yaw_deg",
            "usable", "features", "uv_valid", "ground_truth_xy", "channels", "coco_order",
            "native_camera_width", "native_camera_height", "pose_model_sha256")
    with np.load(path, allow_pickle=False) as source:
        grid = {key: source[key] for key in keys}
    if (int(grid["native_camera_width"]), int(grid["native_camera_height"])) != (640, 480):
        raise ValueError("Only native 640x480 captures may train this model")
    if tuple(grid["channels"]) != CHANNELS or tuple(grid["coco_order"]) != COCO:
        raise ValueError("CV4 feature ordering changed")
    counts = Counter(grid["split"])
    if (counts != {"train": 17664, "validation": 2496, "test": 2880}
            or len(set(grid["episode_id"])) != 23040 or len(set(grid["source_episode_id"])) != 23040
            or set(Counter(grid["split_group"]).values()) != {24}
            or Counter(grid["body_yaw_deg"]) != {degree: 64 for degree in range(360)}):
        raise ValueError("Expected one 960-site balanced grid with unique raw episodes")
    partition_by_site, partition_by_region = {}, {}
    for site, region, split in zip(grid["split_group"], grid["split_neighborhood"], grid["split"], strict=True):
        if partition_by_site.setdefault(site, split) != split or partition_by_region.setdefault(region, split) != split:
            raise ValueError("A ground position or neighborhood appears in multiple partitions")
    prior = {}
    with (DENSE / "capture" / "prior_plan.jsonl").open(encoding="utf-8-sig") as stream:
        for line in stream:
            row = json.loads(line)
            prior[row["split_neighborhood"]] = row["split"]
    if any(prior[zone] != partition for zone, partition in partition_by_region.items()):
        raise ValueError("Grid and protected prior evaluation neighborhoods disagree")
    if (grid["features"].shape != (23040, WIDTH) or grid["uv_valid"].shape != (23040, 17)
            or grid["ground_truth_xy"].shape != (23040, 2)
            or not np.isin(grid["usable"], (0, 1)).all() or not np.isin(grid["uv_valid"], (0, 1)).all()
            or not np.isfinite(grid["features"]).all() or not np.isfinite(grid["ground_truth_xy"]).all()):
        raise ValueError("Broken grid feature or target data")
    d = grid["features"][:, 3::7]
    available = grid["features"][:, 6::7]
    if ((d < 0).any() or (d > 15).any() or not np.isin(available, (0, 1)).all()
            or not np.array_equal(d > 0, available == 1) or (available > grid["uv_valid"]).any()):
        raise ValueError("Native depth and validity flags disagree")
    grid["usable"] = grid["usable"].astype(bool)
    grid["uv_valid"] = grid["uv_valid"].astype(bool)
    return path, grid


def tensors(data, indices, scaler):
    x = layout(data["features"][indices], data["uv_valid"][indices], scaler, WIDTH)
    y = data["ground_truth_xy"][indices].astype(np.float32, copy=False)
    return torch.from_numpy(x), torch.from_numpy(y)


def main():
    torch.set_num_threads(2)
    data_path, data = load_grid()
    train = (data["split"] == "train") & data["usable"]
    val = (data["split"] == "validation") & data["usable"]
    near = data["camera_forward_m"] < NEAR_M
    wide_index = np.flatnonzero(train & ~near)
    near_index = np.flatnonzero(train & near)
    train_index = np.r_[wide_index, near_index]
    valid_index = np.flatnonzero(val)
    sizes = len(wide_index), len(near_index)
    scaler = fit_scaler(data["features"][train_index], data["uv_valid"][train_index])
    training = TensorDataset(*tensors(data, train_index, scaler))
    validation = tensors(data, valid_index, scaler)
    schedules = {"uniform": sizes, "near_weighted": exact_quotas(sizes)}
    metadata = dict(data_sha256=sha256(data_path), data_path=str(data_path), native_resolution=[640, 480],
                    initialization="random", seed=SEED, optimizer="AdamW", learning_rate=.001,
                    weight_decay=.0001, batch_size=BATCH_SIZE, huber_delta_m=HUBER_DELTA_M,
                    maximum_epochs=EPOCHS, patience=PATIENCE, training_usable=int(train.sum()),
                    near_training_usable=len(near_index), near_threshold_m=NEAR_M,
                    validation_usable=int(val.sum()), validation_per_frame_weight="equal",
                    validation_far_edges_4m_20deg=int((val & (data["camera_forward_m"] >= 4.) &
                                                       (abs(data["bearing_deg"]) >= 20.)).sum()),
                    max_used_training_z_m=float(data["features"][train,3::7].max()), candidates={})
    print(f"Native 640x480: {train.sum()} usable train and {val.sum()} usable validation, "
          f"{len(near_index)} unique train views closer than {NEAR_M} m.", flush=True)
    for kind, quotas in schedules.items():
        print(f"{kind}: wide/near draws each epoch = {quotas}", flush=True)
        model, info = fit(training, validation, sizes, quotas, EPOCHS, HERE / f"balanced119_{kind}_loss.jsonl")
        weights = HERE / f"balanced119_{kind}.pt"
        write_checkpoint(weights, model, scaler, validation[0][:16])
        metadata["candidates"][kind] = dict(fit=info, epoch_draws=dict(wide=quotas[0], near=quotas[1]),
                                             checkpoint=str(weights), sha256=sha256(weights))
        print(kind, info, flush=True)
    metadata["selected_by_validation"] = min(metadata["candidates"], key=lambda name:
                                             metadata["candidates"][name]["fit"]["validation_huber"])
    report = HERE / "balanced119_fit.json"
    report.write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print("Selected by validation:",metadata["selected_by_validation"],flush=True)


if __name__ == "__main__":
    main()
