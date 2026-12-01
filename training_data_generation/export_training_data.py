"""Export the training partition of the clear, synthetic and Gazebo datasets.

从无遮挡、合成遮挡和 Gazebo 数据集中导出训练分区。"""

import argparse
from pathlib import Path

import numpy as np

POSITION_REFERENCE = "full_mesh_base_link_xy_bounds_center"
COMMON_COLUMNS = (
    "episode_id", "split_group", "split", "mode", "features", "uv_valid", "usable", "matched",
)
METADATA = ("coco_order", "channels", "pose_model_sha256")


def load(path):
    with np.load(path, allow_pickle=False) as archive:
        return dict(archive)


def write_training_partition(path, data, xy, extra=(), excluded_groups=()):
    train = data["split"] == "train"
    train &= ~np.isin(data["split_group"], excluded_groups)
    values = {key: data[key][train] for key in (*COMMON_COLUMNS, *extra)}
    values.update(
        ground_truth_xy=xy[train],
        ground_truth_distance_m=np.linalg.norm(xy[train], axis=1),
        position_reference=POSITION_REFERENCE,
    )
    values.update({key: data[key] for key in METADATA})
    if values["features"].shape != (train.sum(), 119) or xy.shape != (len(train), 2):
        raise ValueError("Invalid feature or position shape. 特征或位置数组形状无效。")
    if not np.isfinite(values["features"]).all() or not np.isfinite(xy).all():
        raise ValueError("Non-finite feature or target. 特征或真值中存在非有限数值。")
    np.savez_compressed(path, **values)
    print(f"{path.name}: {train.sum()} frames, {values['usable'].sum()} usable for regression "
          f"/ 共 {train.sum()} 帧，{values['usable'].sum()} 帧可用于回归")


def export(clear_path, synthetic_path, gazebo_path, output):
    clear, synthetic, gazebo = [load(path) for path in (clear_path, synthetic_path, gazebo_path)]
    for source in (synthetic, gazebo):
        for key in METADATA:
            np.testing.assert_array_equal(source[key], clear[key])
        if str(source["position_reference"]) != POSITION_REFERENCE:
            raise ValueError("Incompatible localization target. 人体中心真值的定义不一致。")
    # Synthetic occlusion keeps the original person's pose and carries the mesh-based label.
    # 合成遮挡沿用原图的人体位姿，并携带完整网格的中心真值。
    index = synthetic["source_index"]
    if not np.array_equal(np.sort(index), np.arange(len(clear["episode_id"]))):
        raise ValueError("Expected one synthetic derivative per clear frame. 每张无遮挡图应对应一张合成遮挡图。")
    for key in ("split", "split_group"):
        np.testing.assert_array_equal(clear[key][index], synthetic[key])
    np.testing.assert_array_equal(clear["episode_id"][index], synthetic["source_id"])
    clear_xy = np.empty_like(synthetic["ground_truth_xy"])
    clear_xy[index] = synthetic["ground_truth_xy"]
    clear["body_yaw_deg"] = np.empty_like(synthetic["body_yaw_deg"])
    clear["body_yaw_deg"][index] = synthetic["body_yaw_deg"]

    output.mkdir(parents=True, exist_ok=True)
    write_training_partition(output / "clear.npz", clear, clear_xy, ("body_yaw_deg",))
    write_training_partition(
        output / "synthetic_occlusion.npz", synthetic, synthetic["ground_truth_xy"],
        ("source_id", "body_yaw_deg", "severity", "status", "visible_area_ratio"),
    )
    # Hold out whole dynamic pose groups, including related static observations.
    # 按位姿组留出动态片段，包括同组的静态观测。
    dynamic_groups = np.unique(gazebo["split_group"][gazebo["series"] == "dynamic_results"])
    write_training_partition(
        output / "gazebo_occlusion.npz", gazebo, gazebo["ground_truth_xy"],
        ("series", "status", "visible_area_ratio"),
        excluded_groups=dynamic_groups,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clear", type=Path, required=True, help="Full clear feature archive / 完整无遮挡特征归档")
    parser.add_argument("--synthetic", type=Path, required=True, help="Full synthetic occlusion feature archive / 完整合成遮挡特征归档")
    parser.add_argument("--gazebo", type=Path, required=True, help="Full Gazebo feature archive / 完整 Gazebo 特征归档")
    parser.add_argument("--output", type=Path, required=True, help="Output directory / 输出目录")
    args = parser.parse_args()
    export(args.clear, args.synthetic, args.gazebo, args.output)
