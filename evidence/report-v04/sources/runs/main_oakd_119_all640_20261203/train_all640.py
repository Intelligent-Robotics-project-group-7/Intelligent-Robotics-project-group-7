"""Train CV4 from scratch with original 640x480 RGB-D train and validation features."""

import json
from pathlib import Path
import sys

import numpy as np
import torch
from torch.utils.data import TensorDataset


HERE = Path(__file__).resolve().parent
DENSE = HERE.parent / "main_oakd_119_dense20160_20261203"
sys.path.insert(0, str(DENSE))
from fit_dense_oakd import (
    BATCH_SIZE, EPOCHS, HUBER_DELTA_M, NEAR_M, OLD_DATA, OLD_DATA_HASH, PATIENCE,
    SEED, WIDTH, exact_quotas, fit, fit_scaler, layout, load_dense, sha256, write_checkpoint,
)
from fit_native_oakd import VAL_DRAWS


def check_depth(features, present):
    z = features[:, 3::7]
    valid = features[:, 6::7] == 1
    if (not np.isfinite(features).all() or not np.array_equal(valid, z > 0)
            or (z < 0).any() or (z > 15.).any() or (valid & ~present).any()):
        raise ValueError("Depth features violate original RGB-D observations policy")
    return float(z.max())


def native_width(packet):
    size = tuple(int(packet[f"native_camera_{key}"].item()) for key in ("width", "height"))
    if size != (640, 480):
        raise ValueError(f"Expected native 640x480 data, found {size}")


def load_validation(path, reference, detector_hash):
    with np.load(path, allow_pickle=False) as archive:
        native_width(archive)
        if str(archive["pose_model_sha256"].item()) != detector_hash:
            raise ValueError("Validation detector differs from training detector")
        data = {key: archive[key] for key in ("episode_id", "features", "uv_valid", "usable", "ground_truth_xy",
                                             "camera_forward_m", "bearing_deg", "split_neighborhood", "split")}
    same = reference["split"] == "validation"
    ids = data["episode_id"]
    if (len(ids) != 144 or len(set(ids)) != 144 or set(reference["episode_id"][same]) != set(ids)
            or set(data["split"]) != {"validation"}):
        raise ValueError("Validation contains a different set of poses or partition")
    order = {episode: i for i, episode in enumerate(ids)}
    indices = [order[episode] for episode in reference["episode_id"][same]]
    data = {key: array[indices] for key, array in data.items()}
    np.testing.assert_allclose(data["ground_truth_xy"], reference["ground_truth_xy"][same], rtol=0, atol=.005)
    for key in ("camera_forward_m", "bearing_deg", "split_neighborhood"):
        np.testing.assert_array_equal(data[key], reference[key][same])
    if data["features"].shape != (144, WIDTH) or data["uv_valid"].shape != (144, 17):
        raise ValueError("Validation features use an unexpected layout")
    data["usable"] = data["usable"].astype(bool)
    data["uv_valid"] = data["uv_valid"].astype(bool)
    return data


def train():
    torch.set_num_threads(2)
    if sha256(OLD_DATA) != OLD_DATA_HASH:
        raise ValueError("The frozen split reference changed")
    # The earlier capture supplies the frozen pose list only. Model tensors are 640x480-source features.
    reference_keys = ("episode_id", "split", "split_group", "split_neighborhood",
                      "ground_truth_xy", "camera_forward_m", "bearing_deg")
    with np.load(OLD_DATA, allow_pickle=False) as archive:
        reference = {key: archive[key] for key in reference_keys}
    data_path = DENSE / "training_data.npz"
    manifest = json.loads((DENSE / "dense_119_metrics.json").read_text(encoding="utf-8"))
    if sha256(data_path) != manifest["dataset_sha256"]:
        raise ValueError("The 20,160-frame native training dataset changed")
    with np.load(data_path, allow_pickle=False) as archive:
        native_width(archive)
        detector_hash = str(archive["pose_model_sha256"].item())
    data = load_dense(data_path, reference, pilot=False)
    val_path = HERE / "validation_640.npz"
    val_data = load_validation(val_path, reference, detector_hash)
    train_max_z = check_depth(data["features"], data["uv_valid"])
    val_max_z = check_depth(val_data["features"], val_data["uv_valid"])

    near = data["camera_forward_m"] < NEAR_M
    wide_rows = np.flatnonzero(data["usable"] & ~near)
    near_rows = np.flatnonzero(data["usable"] & near)
    sizes = len(wide_rows), len(near_rows)
    quotas = exact_quotas(sizes)
    training_rows = np.r_[wide_rows, near_rows]
    scaler_rows = np.r_[wide_rows, np.tile(near_rows, 3)]
    scaler = fit_scaler(data["features"][scaler_rows], data["uv_valid"][scaler_rows])
    train_x = layout(data["features"][training_rows], data["uv_valid"][training_rows], scaler, WIDTH)
    train_xy = data["ground_truth_xy"][training_rows].astype(np.float32, copy=False)
    train_tensors = TensorDataset(torch.from_numpy(train_x), torch.from_numpy(train_xy))

    near_validation = val_data["camera_forward_m"] < NEAR_M
    val_rows = np.r_[np.flatnonzero(val_data["usable"] & ~near_validation),
                     np.tile(np.flatnonzero(val_data["usable"] & near_validation), 3)]
    if not len(val_rows):
        raise ValueError("The native validation split has no usable observations")
    choices = np.resize(np.random.default_rng(11).permutation(val_rows), VAL_DRAWS)
    assert len(set(choices)) == val_data["usable"].sum()
    val_x = layout(val_data["features"][choices], val_data["uv_valid"][choices], scaler, WIDTH)
    val_xy = val_data["ground_truth_xy"][choices].astype(np.float32, copy=False)
    val = torch.from_numpy(val_x), torch.from_numpy(val_xy)
    print(f"Native 640 RGB-D train {len(training_rows)}/{len(data['episode_id'])}, "
          f"validation {len(set(choices))}/144; epoch draws {quotas}", flush=True)

    model, history = fit(train_tensors, val, sizes, quotas, EPOCHS, HERE / "all640_loss.jsonl")
    weight = HERE / "main_oakd_seed44_119_all640.pt"
    write_checkpoint(weight, model, scaler, val[0][:16])
    report = dict(
        seed=SEED, initialization="random", training_resolution=[640, 480], validation_resolution=[640, 480],
        training_frames=len(data["episode_id"]), training_usable=len(training_rows), training_epoch_draws=quotas,
        validation_frames=144, validation_usable=len(set(choices)), validation_draws=VAL_DRAWS,
        maximum_epochs=EPOCHS, patience=PATIENCE, batch_size=BATCH_SIZE, huber_delta_m=HUBER_DELTA_M,
        learning_rate=.001, optimizer="AdamW", weight_decay=.0001, training_max_used_z_m=train_max_z,
        validation_max_used_z_m=val_max_z, training_sha256=sha256(data_path),
        validation_sha256=sha256(val_path), detector_sha256=detector_hash,
        fit=history, checkpoint=dict(path=str(weight), sha256=sha256(weight)),
    )
    (HERE / "all640_fit.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(report["fit"], flush=True)


if __name__ == "__main__":
    train()
