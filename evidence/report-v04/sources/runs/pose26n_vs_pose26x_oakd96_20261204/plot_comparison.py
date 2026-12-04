"""Plot the verified, same-model-localiser comparison."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
data = json.loads((HERE / "comparison_summary.json").read_text())
cells = data["cells"]
models = (("x", "YOLO26x-Pose", "#295a86"), ("n", "YOLO26n-Pose", "#16806d"))
widths = ("320", "640")
size_labels = ("320 × 240", "640 × 480")
fig, axes = plt.subplots(2, 2, figsize=(11, 7.2), layout="constrained")
fig.suptitle("Pose detector swap with a fixed OAK-D localiser", x=.015, ha="left",
             fontweight="bold", fontsize=16)


def grouped(axis, title, ylabel, metric, decimals):
    group = np.arange(2)
    for i, (key, name, color) in enumerate(models):
        y = [cells[w]["all"][key][metric] for w in widths]
        bars = axis.bar(group + (i - .5)*.32, y, width=.28, color=color, label=name)
        axis.bar_label(bars, fmt=f"%.{decimals}f", padding=3, fontsize=9)
    axis.set_title(title, loc="left", fontweight="bold")
    axis.set_xticks(group, size_labels)
    axis.set_ylabel(ylabel)
    axis.margins(y=.24)


grouped(axes[0, 0], "Paired position error", "Mean XY error (cm)", "mean_xy_cm", 2)
axes[0, 0].legend(frameon=False, ncols=2, fontsize=8, loc="upper left")
grouped(axes[0, 1], "Effective CPU replay rate", "Valid XY outputs per second", "tracker_gate_fps", 2)
grouped(axes[1, 0], "CPU work per frame", "Process CPU time (ms)", "cpu_ms_per_frame", 1)

axis = axes[1, 1]
values = [data["runs"][name]["peak_rss_mib"] for name, _, _ in models]
bars = axis.bar([0, 1], values, width=.48, color=[color for _, _, color in models])
axis.bar_label(bars, fmt="%.0f", padding=3, fontsize=9)
axis.set_title("Peak resident process memory", loc="left", fontweight="bold")
axis.set_xticks((0, 1), [label for _, label, _ in models])
axis.set_ylabel("Peak working set (MiB)")
axis.margins(y=.24)

for axis in axes.flat:
    axis.grid(axis="y", color="#dfe7ee", alpha=.9)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)

fig.supxlabel("96 matched frames per camera stream · identical MLP · Windows CPU replay, two ONNX inference threads",
              fontsize=9, color="#43546a")
fig.savefig(HERE / "pose26n_vs_pose26x_comparison.png", dpi=165, facecolor="white")

