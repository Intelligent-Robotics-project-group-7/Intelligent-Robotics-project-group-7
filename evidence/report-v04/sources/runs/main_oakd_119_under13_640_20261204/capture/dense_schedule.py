"""Sample independent near-field train poses within the frozen spatial split."""
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

SEED = 441304
WALL_SIZE = (.12, 90., 100.)
PARK_WALL = (-15., 0., 50., 0.)


def make_plan(vertices, prior_plan_path):
    rows = [json.loads(line) for line in Path(prior_plan_path).read_text(encoding="utf-8-sig").splitlines()]
    zones = {}
    for row in rows:
        assert zones.setdefault(row["split_neighborhood"], row["split"]) == row["split"]
    sectors = [i for i in range(8) if zones[f"n0-{i}"] == "train"]
    assert sectors == [0, 3, 4, 7]
    rng = np.random.default_rng(SEED)
    plan = []
    # Every yaw visits each of six equally wide depth bands; every band is balanced across four train sectors.
    for band in range(6):
        yaw_order = rng.permutation(360).tolist()
        for i, yaw in enumerate(yaw_order):
            sector = sectors[i % 4]
            while True:
                depth = .655 + ((band + rng.random()) / 6) * (1.289 - .655)
                half = np.interp(depth, [.84, 1.43, 2.75, 5.53], [18., 22., 27., 31.])
                bearing = float(((sector + rng.uniform(.07, .93)) / 4 - 1.) * half)
                x, y = depth - .0596, depth * math.tan(math.radians(bearing))
                if math.hypot(x, y) < 1.29:
                    break
            angle = math.atan2(-y, -x) + math.radians(yaw)
            c, s = math.cos(angle), math.sin(angle)
            cloud = vertices[:, :2] @ np.array([[c, s], [-s, c]])
            xy = np.array([x, y]) - (cloud.min(0) + cloud.max(0)) / 2
            front, rear = cloud[:, 0].min() + xy[0], cloud[:, 0].max() + xy[0]
            assert front > .2 and front + .0596 > .30
            gap = rng.uniform(1., 40.)
            group = f"under13-b{band}-i{i:03d}"
            plan.append(dict(episode_id=f"oakd119-{group}-y{yaw:03d}", split="train",
                             split_neighborhood=f"n0-{sector}", split_group=group,
                             mode="clear", sample_stratum="under13_train_continuous", body_yaw_deg=yaw,
                             camera_forward_m=depth, requested_center_xy=[x, y], bearing_deg=bearing,
                             person_pose_world=[*xy.tolist(), 0., angle], variant="wall",
                             actor_rear_world_x_m=float(rear), wall_gap_m=gap, wall_front_world_x_m=rear+gap,
                             wall_width_m=WALL_SIZE[1], wall_height_m=WALL_SIZE[2], wall_center_world_y_m=0.,
                             wall_bottom_world_z_m=0., wall_pose_world=[rear+gap+WALL_SIZE[0]/2,0.,50.,0.]))
    assert Counter(r["body_yaw_deg"] for r in plan) == {a: 6 for a in range(360)}
    assert len(set(tuple(r["requested_center_xy"]) for r in plan)) == 2160
    rng.shuffle(plan)
    return plan
