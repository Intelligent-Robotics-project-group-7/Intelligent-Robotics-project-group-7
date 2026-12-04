"""Plot signed paired errors at every distance in the expanded holdout."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


HERE = Path(__file__).resolve().parent
MAIN = "main_yolo26n"
CV4 = "balanced_near_weighted"
COLORS = ("#bd4c20", "#176ba1")

with (HERE / "comparison_frames.csv").open(encoding="utf-8", newline="") as stream:
    rows = [row for row in csv.DictReader(stream) if row["dataset"] == "expanded_2880"]
data = np.array([
    [float(row[key] or "nan") for key in (
        "camera_forward_m", f"{MAIN}_x_error_cm", f"{MAIN}_y_error_cm",
        f"{CV4}_x_error_cm", f"{CV4}_y_error_cm",
    )]
    for row in rows
])
data = data[np.isfinite(data).all(axis=1)]
distance = data[:, 0]

fig, axes = plt.subplots(1, 2, figsize=(11.2, 4.1), layout="constrained", sharey=True)
fig.suptitle("Full-body centre localisation | Gazebo OAK-D, 640 × 480", fontsize=15, fontweight="bold", x=.02, ha="left")
bins = (0.0, 1.3, 2.15, 3, 4, 4.8, 5.5, 10.0)
for index, ax in enumerate(axes):
    ax.axvspan(distance.min() - .05, 1.3, color="#eceff2", alpha=.8, zorder=-1)
    ax.axhline(0, color="#52616d", lw=.8)
    for method, label in enumerate(("main (YOLO26n + torso depth)", "CV4 (near-weighted MLP)")):
        errors = data[:, 1 + 2 * method + index]
        color = COLORS[method]
        ax.scatter(distance, errors, color=color, s=7, edgecolors="none", alpha=.14, rasterized=True)
        centres, medians = [], []
        for lower, upper in zip(bins[:-1], bins[1:]):
            selected = (distance >= lower) & (distance < upper)
            if selected.any():
                centres.append(np.median(distance[selected]))
                medians.append(np.median(errors[selected]))
        ax.plot(centres, medians, color=color, marker="o", markersize=4, lw=1.8, label=label)
    ax.set_title(f"Signed {'X' if index == 0 else 'Y'} error", loc="left", fontweight="bold")
    ax.set_xlabel("True camera-forward distance (m)")
    ax.grid(axis="y", alpha=.2)
    ax.spines[["top", "right"]].set_visible(False)
axes[0].set_ylabel("Prediction minus ground truth (cm)")
axes[1].legend(loc="lower right", frameon=False, fontsize=8, title=f"{len(data):,} paired frames · lines show medians")
fig.savefig(HERE / "main_vs_cv4_signed_errors.png", dpi=180, facecolor="white")


