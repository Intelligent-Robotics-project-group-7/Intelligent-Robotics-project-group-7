"""Plan new Gazebo poses for sparse training regions and underrepresented headings."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scenes import camera_project, rotation, transform

SEED = 20261211
NEAR_SPLIT_SEED = 20261209
BUDGET = 1440
MIN_YAW = 40
CANDIDATES_PER_ANGLE = 1600
CELL_WIDTH = 0.30
X_EDGES = np.linspace(1., 5.8, 17)
Y_EDGES = np.linspace(-3.9, 3.9, 27)


def read_training():
    near_path = ROOT / "mlp119/near_clear_2160"
    wide_yaw = {}
    for name in ("gaussian_20160", "edge_retrain_B"):
        with (ROOT / "mlp119" / name / "plan.jsonl").open(encoding="utf-8") as f:
            for line in f:
                pose = json.loads(line)
                wide_yaw[pose["episode_id"]] = int(pose["body_yaw_deg"])

    points, yaw = [], []
    for filename in ("wide_reference.npz", "dataset119.npz"):
        with np.load(near_path / filename, allow_pickle=False) as data:
            train = (data["split"] == "train") & data["usable"]
            points.append(data["ground_truth_xy"][train])
            heading = data["body_yaw_deg"] if "body_yaw_deg" in data else np.array(
                [wide_yaw[key] for key in data["episode_id"]]
            )
            yaw.append(heading[train])
    return np.concatenate(points), np.concatenate(yaw)


def cells(xy):
    xi = np.searchsorted(X_EDGES, xy[:, 0], side="right") - 1
    yi = np.searchsorted(Y_EDGES, xy[:, 1], side="right") - 1
    valid = ((xi >= 0) & (xi < len(X_EDGES) - 1) &
             (yi >= 0) & (yi < len(Y_EDGES) - 1))
    return xi, yi, valid


def split_groups(forward, bearing, yaw, near):
    depth = np.where(
        near, np.searchsorted([1.20, 1.65], forward),
        np.floor((forward - 2.15) / .57).astype(int),
    )
    azimuth = np.floor((bearing + np.where(near, 32., 36.)) /
                       np.where(near, 12.8, 14.4)).astype(int)
    return depth, (azimuth * 24 + yaw // 15)


def generate_candidates(config, vertices, rng):
    robot = config["robot_spawn_world_xyz_yaw"]
    offset = np.array(config["camera"]["origin_base_m"])
    hull = vertices[ConvexHull(vertices).vertices]
    near_sample = vertices[np.arange(0, len(vertices), 11)]
    shape = (len(X_EDGES) - 1, len(Y_EDGES) - 1)
    coverage = np.zeros(shape, dtype=int)
    wide_split = np.random.default_rng(913).permutation(600).reshape(5, 120)
    near_split = np.stack([
        np.random.default_rng([NEAR_SPLIT_SEED, 79, i]).permutation(120)
        for i in range(3)
    ])
    angle_rows = []
    for yaw in range(360):
        forward = rng.uniform(.85, 5., CANDIDATES_PER_ANGLE)
        lateral = rng.uniform(-3.64, 3.64, CANDIDATES_PER_ANGLE)
        bearing = np.rad2deg(np.arctan2(lateral, forward))
        near = forward < 2.15
        in_field = (bearing >= np.where(near, -32., -36.)) & (
            bearing < np.where(near, 32., 36.))
        forward, lateral, bearing, near = (a[in_field] for a in (forward, lateral, bearing, near))
        angle = np.arctan2(-lateral, -forward) + np.deg2rad(yaw)
        c, s = np.cos(angle)[:, None], np.sin(angle)[:, None]

        forward_hull = c * hull[:, 0] - s * hull[:, 1] + forward[:, None]
        lateral_hull = s * hull[:, 0] + c * hull[:, 1] + lateral[:, None]
        base_centers = np.column_stack((
            (forward_hull.min(1) + forward_hull.max(1)) / 2 + offset[0],
            (lateral_hull.min(1) + lateral_hull.max(1)) / 2 + offset[1]
        ))
        depth_ok = forward_hull.min(1) >= .12
        u = 320. - 320. * lateral_hull / forward_hull
        v = 240. - 320. * (hull[:, 2] - offset[2]) / forward_hull
        full = ((u >= 2) & (u < 638) & (v >= 2) & (v < 478)).all(axis=1)
        close_forward = c[near] * near_sample[:, 0] - s[near] * near_sample[:, 1] + forward[near, None]
        close_lateral = s[near] * near_sample[:, 0] + c[near] * near_sample[:, 1] + lateral[near, None]
        close_u = 320. - 320. * close_lateral / close_forward
        close_v = 240. - 320. * (near_sample[:, 2] - offset[2]) / close_forward
        close = ((close_u >= 2) & (close_u < 638) & (close_v >= 2) & (close_v < 478)).mean(axis=1) >= .15
        observed = full.copy()
        observed[near] = close

        xi, yi, in_grid = cells(base_centers)
        physically_valid = observed & depth_ok & in_grid
        # This area estimate ignores data partitions. It reflects the same camera acceptance as the plans.
        np.add.at(coverage, (xi[physically_valid], yi[physically_valid]), 1)
        depth, group = split_groups(forward, bearing, yaw, near)
        training = np.empty(len(near), dtype=bool)
        training[near] = near_split[depth[near], group[near]] < 84
        training[~near] = wide_split[depth[~near], group[~near]] < 420
        valid = physically_valid & training
        angle_rows.append(np.column_stack((
            np.full(valid.sum(), yaw), forward[valid], lateral[valid], bearing[valid], angle[valid],
            near[valid], depth[valid], group[valid], base_centers[valid], xi[valid], yi[valid]
        )))

    candidates = np.concatenate(angle_rows)
    proposal_area_m2 = (5. - .85) * 7.28
    proposals_per_cell = (CANDIDATES_PER_ANGLE * 360 * CELL_WIDTH**2 / proposal_area_m2)
    accessible_fraction = np.clip(coverage / proposals_per_cell, 0., 1.)
    return candidates, accessible_fraction


def choose(candidates, ratio, training_points, training_yaw, rng):
    before, _, _ = np.histogram2d(*training_points.T, bins=(X_EDGES, Y_EDGES))
    if int(before.sum()) != len(training_points):
        raise ValueError("A training position falls outside the density grid")
    new = before.copy()
    yaw_before = np.bincount(training_yaw, minlength=360)
    yaw_counts = yaw_before.copy()
    xi, yi = candidates[:, 10:12].astype(int).T
    # Closed or marginal boundary cells should not absorb new data merely for being empty.
    take = ratio[xi, yi] >= .28
    candidates = candidates[take]
    xi, yi = candidates[:, 10:12].astype(int).T
    degrees = candidates[:, 0].astype(int)
    if np.bincount(degrees, minlength=360).min() == 0:
        raise ValueError("A heading has no candidate in a training cell")
    used = np.zeros(len(candidates), dtype=bool)
    selected = []
    for _ in range(BUDGET):
        viable = ~used
        min_yaw = int(yaw_counts.min())
        if min_yaw < MIN_YAW:
            viable &= yaw_counts[degrees] == min_yaw
        possible = np.flatnonzero(viable)
        estimate = new[xi[possible], yi[possible]] / ratio[xi[possible], yi[possible]]
        best_cells = possible[estimate == estimate.min()]
        chosen_yaw_count = yaw_counts[degrees[best_cells]]
        tied = best_cells[chosen_yaw_count == chosen_yaw_count.min()]
        idx = rng.choice(tied)
        used[idx] = True
        selected.append(idx)
        new[xi[idx], yi[idx]] += 1
        yaw_counts[degrees[idx]] += 1
    if yaw_counts.min() < MIN_YAW:
        raise ValueError("The capture budget cannot complete the requested heading quota")
    return candidates[selected], before.astype(int), (new - before).astype(int), yaw_before, yaw_counts


def planned_rows(selected, config, vertices, rng):
    robot = config["robot_spawn_world_xyz_yaw"]
    offset = np.array(config["camera"]["origin_base_m"])
    origin = transform(offset, robot)
    axes = rotation(robot[3])
    k = [320., 0., 320., 0., 320., 240., 0., 0., 1.]
    for index, choice in enumerate(selected[rng.permutation(len(selected))]):
        yaw, forward, lateral, bearing, angle, near, depth, group, x, y, xi, yi = choice
        world_center = transform([forward + offset[0], lateral + offset[1], 0.], robot)
        pose = [*world_center, robot[3] + angle]
        camera_mesh = (transform(vertices, pose) - origin) @ axes
        pixels = camera_project(camera_mesh, k)
        in_frame = ((pixels >= [2., 2.]) & (pixels < [638., 478.])).all(axis=1)
        if camera_mesh[:, 0].min() < .12 or (in_frame.mean() < .13 if near else not in_frame.all()):
            raise ValueError(f"Pose {index} fails exact mesh visibility checks")
        mesh_xy = ((camera_mesh[:, :2].min(0) + camera_mesh[:, :2].max(0)) / 2 + offset[:2])
        np.testing.assert_allclose(mesh_xy, [x, y], atol=1e-9, rtol=0)
        yield dict(
            episode_id=f"spatial-balance-{SEED}-{index:07d}", group="continuous",
            mode="near_clear" if near else "clear", asset="stand", asset_family="actor_stand",
            repeat=index // 360, body_yaw_deg=int(yaw), distance_m=float(forward),
            bearing_deg=float(bearing), person_pose_world=[float(v) for v in pose],
            split_group=f"near-cell-{int(depth)}-{int(group):03d}" if near else f"cell-{int(depth) * 120 + int(group)}",
            split="train", planned_center_xy_base_m=[float(x), float(y)], spatial_cell=[int(xi), int(yi)]
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "mlp119/spatial_balance_v1")
    args = parser.parse_args()
    rng = np.random.default_rng(SEED)
    config = json.loads((ROOT / "experiment.json").read_text(encoding="utf-8"))
    with np.load(ROOT / "assets/stand.npz", allow_pickle=False) as asset:
        vertices = asset["vertices"]
    existing_xy, existing_yaw = read_training()
    candidates, ratio = generate_candidates(config, vertices, rng)
    selected, before, additions, yaw_before, yaw_final = choose(
        candidates, ratio, existing_xy, existing_yaw, rng)
    plans = list(planned_rows(selected, config, vertices, rng))
    assert len(plans) == len({tuple(row["person_pose_world"]) for row in plans}) == BUDGET
    report = dict(seed=SEED, planned=len(plans), original_train_rows=len(existing_xy),
                  planned_near=sum(r["mode"] == "near_clear" for r in plans),
                  planned_wide=sum(r["mode"] == "clear" for r in plans), candidates=len(candidates),
                  yaw_target=MIN_YAW, yaw_before=yaw_before.tolist(),
                  yaw_planned=(yaw_final-yaw_before).tolist(), yaw_projected_total=yaw_final.tolist(),
                  split_assignment=dict(wide_seed=913, near_seed=NEAR_SPLIT_SEED,
                                        description="Existing held-out groups preserved"),
                  grid=dict(x_edges_m=X_EDGES.tolist(), y_edges_m=Y_EDGES.tolist(),
                            cell_width_m=CELL_WIDTH, accessible_fraction=ratio.tolist(),
                            training_before=before.tolist(), planned_additions=additions.tolist()))
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / "plan.jsonl").open("w", encoding="utf-8") as f:
        for row in plans:
            f.write(json.dumps(row, allow_nan=False) + "\n")
    (args.output / "planning.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Planned {len(plans)} new captures, {report['planned_near']} near and {report['planned_wide']} wide. "
          f"Minimum distinct training poses per degree projects from {yaw_before.min()} to {yaw_final.min()}.",
          flush=True)


if __name__ == "__main__":
    main()

