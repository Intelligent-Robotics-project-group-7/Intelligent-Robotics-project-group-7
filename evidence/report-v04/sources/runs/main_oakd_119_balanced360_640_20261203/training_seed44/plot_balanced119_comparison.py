"""Draw the same 640-native test cohorts for three frozen 119-dimensional models."""

from pathlib import Path
import sys

from matplotlib import font_manager
from matplotlib.figure import Figure
import numpy as np
import torch


HERE = Path(__file__).resolve().parent
RUNS = HERE.parents[1]
DENSE = RUNS / "main_oakd_119_dense20160_20261203"
sys.path.insert(0, str(DENSE))
from fit_dense_oakd import NORMALIZER_KEYS, WIDTH, build_model, infer, measure


def load_model(path):
    archive = torch.load(path, map_location="cpu", weights_only=True)
    model = build_model(WIDTH).eval()
    model.load_state_dict(archive["weights"])
    scaler = tuple(archive["normalization"][key].numpy() for key in NORMALIZER_KEYS)
    return model, scaler


def figure_data():
    torch.set_num_threads(2)
    configurations = (
        (RUNS / "main_oakd_119_all640_20261203" / "main_oakd_seed44_119_all640.pt",
         "上一版全 640", "#586d82"),
        (HERE / "balanced119_uniform.pt", "新网格 · 每帧一次", "#3f9b91"),
        (HERE / "balanced119_near_weighted.pt", "新网格 · 近距加权", "#bc6c35"),
    )
    models = [load_model(path) for path, _, _ in configurations]
    archives = (RUNS / "main_oakd_119_rear_wall_1to40m_20261203" / "wall_pose_data.npz",
                HERE.parent / "balanced360_features_640.npz")
    records = []
    for i, path in enumerate(archives):
        with np.load(path, allow_pickle=False) as packet:
            data = {key: packet[key] for key in ("episode_id","features","uv_valid","usable","ground_truth_xy",
                                                "camera_forward_m","bearing_deg")}
            part = packet["variant"] == "clean" if i == 0 else packet["split"] == "test"
        shared = part & data["usable"]
        x, angle = data["camera_forward_m"],data["bearing_deg"]
        groups = (shared, shared & (x < 1.3), shared & (x >= 4.8) & (angle <= -20))
        scores = []
        for model, scaler in models:
            xy = infer(model, scaler, data, shared, WIDTH, depth_in_metres=True)
            scores.append([measure(xy[group], data["ground_truth_xy"][group])["xy_mean_cm"] for group in groups])
        records.append(([group.sum() for group in groups], scores))
    return configurations, records


def main():
    configurations, records = figure_data()
    reg = font_manager.FontProperties(fname="C:/Windows/Fonts/msyh.ttc", size=10.5)
    bold = font_manager.FontProperties(fname="C:/Windows/Fonts/msyhbd.ttc")
    ink, muted, grid = "#183348","#526c7e","#dce7ec"
    fig = Figure(figsize=(14.3, 6.25), dpi=155, facecolor="#f5f8fa")
    fig.text(.057,.921,"逐度均衡网格重训后的定位误差",color=ink,fontsize=25,fontproperties=bold)
    fig.text(.058,.842,"三版共用同一帧的原生 640×480 输入   /   平面 XY 平均误差，越低越好",
             fontsize=12,fontproperties=reg,color=muted)
    for i, (title, (n, scores)) in enumerate(zip(("原留出测试","新增网格留出测试"),records,strict=True)):
        panel = fig.add_axes([.064+i*.477,.205,.400,.493])
        panel.set_facecolor("white")
        panel.grid(axis="y",color=grid,lw=.65)
        panel.set_axisbelow(True)
        panel.tick_params(colors=muted,labelsize=9)
        for spine in panel.spines.values():
            spine.set_color("#c8d7de")
        for j, ((_, label, color), values) in enumerate(zip(configurations,scores,strict=True)):
            bars = panel.bar(np.arange(3)+(j-1)*.240,values,width=.219,label=label,color=color)
            panel.bar_label(bars,labels=[f"{v:.2f}" for v in values],padding=3,fontsize=8.5,color=ink)
        panel.set_title(title,loc="left",pad=10,fontproperties=bold,fontsize=15,color=ink)
        panel.set_ylabel("XY 误差（厘米）",fontproperties=reg,color=ink)
        panel.set_xticks(np.arange(3),[f"{name}\n{amount:,} 帧" for name,amount in
                                     zip(("整体","近距 <1.3 m","远右侧 ≥4.8 m"),n,strict=True)],fontproperties=reg)
        panel.set_ylim(0,8.65)
        if i == 0:
            handles, labels = panel.get_legend_handles_labels()
            fig.legend(handles,labels,loc="upper left",bbox_to_anchor=(.054,.812),ncol=3,frameon=False,
                       prop=reg,labelcolor=ink)
    fig.text(.058,.076,"新网格两版均从头训练，分别按同一原生 640 验证集选权重。远右侧按方位角 ≤−20° 统计。",
             fontproperties=reg,color=muted,fontsize=10.5)
    fig.savefig(HERE / "balanced119_comparison.png",dpi=155)


if __name__ == "__main__":
    main()
