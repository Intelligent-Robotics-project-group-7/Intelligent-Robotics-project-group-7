"""Render the new near-position coverage and the paired error by distance."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
GRID = HERE.parent / "main_oakd_119_balanced360_640_20261203/balanced360_features_640.npz"
COLORS = ["#808a96", "#5c8dbe", "#143e72", "#dd8955", "#179376"]

with np.load(GRID, allow_pickle=False) as base, np.load(HERE / "near_features_640.npz", allow_pickle=False) as new:
    base_mask = (base["split"] == "train") & (base["camera_forward_m"] < 1.3)
    base_xy = base["ground_truth_xy"][base_mask]
    near_xy = new["ground_truth_xy"]
    match = new["usable"].astype(bool)

report = json.loads((HERE / "near_full_test_metrics.json").read_text(encoding="utf-8"))
scores = report["metrics"]["expanded_2880"]
parts = (("distance_0.65_to_0.8", "0.65–0.8"), ("distance_0.8_to_1", "0.8–1.0"),
         ("distance_1_to_1.15", "1.0–1.15"), ("distance_1.15_to_1.3", "1.15–1.3"))
models = (
    ("previous_all640", "Earlier all640"),
    ("balanced_uniform", "Grid uniform"),
    ("balanced_near_weighted", "Grid weighted"),
    ("CV4-N01", "N01 · same mix"),
    ("CV4-N02", "N02 · more under 1.3 m"),
)

fig, (ax, bx) = plt.subplots(1, 2, figsize=(12.4, 5.0), gridspec_kw={"width_ratios": [1, 1.5]}, layout="constrained")
fig.suptitle("Close-range CV4 | Gazebo native RGB-D, 640 × 480", fontsize=15, fontweight="bold", x=.01, ha="left")
ax.set_title("Training positions under 1.3 m", loc="left", fontweight="bold")
ax.scatter(near_xy[~match, 0], near_xy[~match, 1], s=9, color="#bbbfc5", alpha=.72,
           label=f"New · no usable pose ({(~match).sum():,} frames)")
ax.scatter(near_xy[match, 0], near_xy[match, 1], s=6, color="#179376", alpha=.35,
           label=f"New · usable pose ({match.sum():,} frames)")
ax.scatter(base_xy[:, 0], base_xy[:, 1], s=26, color="#143e72", alpha=.82,
           label=f"Existing grid ({len(base_xy):,} frames)")
ax.set(xlabel="Position X in base_link (m)", ylabel="Position Y in base_link (m)", aspect="equal")
ax.grid(alpha=.2)
ax.legend(frameon=False, fontsize=8, loc="upper right")

bx.set_title("Expanded holdout | paired XY error by distance", loc="left", fontweight="bold")
labels = [f"{distance}\n{scores[key]['paired']} frames" for key, distance in parts]
for idx, ((model, name), color) in enumerate(zip(models, COLORS, strict=True)):
    position = np.arange(len(parts)) + (idx - 2) * .15
    error = [scores[key]["models"][model]["xy_mean_cm"] for key, _ in parts]
    bx.bar(position, error, width=.14, color=color, label=name, zorder=2)
bx.set(ylabel="Mean XY error (cm)", xlabel="Optical forward distance (m)")
bx.set_xticks(np.arange(len(parts)), labels)
bx.grid(axis="y", alpha=.2, zorder=1)
bx.legend(frameon=False, fontsize=8, loc="upper right", ncols=2)
for axis in (ax, bx):
    axis.spines[["top", "right"]].set_visible(False)
fig.savefig(HERE / "near_capture_and_comparison.png", dpi=180, facecolor="white")


