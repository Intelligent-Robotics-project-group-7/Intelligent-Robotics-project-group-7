"""Assign individually balanced integer headings to the native 640 Cartesian grid."""

from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
RUNS = HERE.parent
FINE = RUNS / "main_oakd_119_uniform_fine640_20261203"
COARSE = RUNS / "main_oakd_119_uniform_exact640_20261203"
DENSE_CAPTURE = RUNS / "main_oakd_119_dense20160_20261203" / "capture"
sys.path.insert(0, str(DENSE_CAPTURE))
from dense_schedule import CAMERA_ORIGIN, nominal_half_view


def records(path):
    with path.open(encoding="utf-8-sig") as stream:
        return [json.loads(line) for line in stream]


def grid_sites():
    sites = {}
    fields = ("split_neighborhood", "split", "mode", "requested_center_xy", "camera_forward_m", "bearing_deg")
    for row in records(FINE / "fine_grid_targets.jsonl"):
        xy = tuple(row["requested_center_xy"])
        sites[xy] = {key: row[key] for key in fields}
    assert len(sites) == 957
    regions = {row["split_neighborhood"]: row["split"] for row in records(DENSE_CAPTURE / "prior_plan.jsonl")}
    # The immediately adjacent near row supplies three symmetric, visible lattice sites.
    x = .625
    distance = x - CAMERA_ORIGIN[0]
    limit = nominal_half_view(distance)
    for qy in range(-26, 27):
        y = qy / 8
        bearing = float(np.degrees(np.arctan2(y, distance)))
        if abs(bearing) >= limit:
            continue
        zone = f"n0-{int(np.floor((bearing/limit+1.)*4))}"
        sites[(x,y)] = dict(split_neighborhood=zone, split=regions[zone], mode="clear",
                            requested_center_xy=[x,y], camera_forward_m=distance,bearing_deg=bearing)
    assert len(sites) == 960 and all((x,-y) in sites for x,y in sites)
    assert Counter(site["split"] for site in sites.values()) == {"train":736,"validation":104,"test":120}
    return sites


def quotas(split, sector):
    # The 736/104/120 sites distribute as 49(+1), 7(-1), 8 for the 15 offsets.
    extra = (7 * sector + 3) % 15
    result = np.full(15, {"train":49,"validation":7,"test":8}[split], dtype=int)
    result[extra] += {"train":1,"validation":-1,"test":0}[split]
    return result


def balanced_plan():
    rng = np.random.default_rng(441360)
    sites = grid_sites()
    coarse = {(tuple(row["requested_center_xy"]),row["body_yaw_deg"]): row
              for row in records(COARSE / "exact_grid_targets.jsonl")}
    coarse_fresh = {row["episode_id"]: row for row in records(COARSE / "capture/frames.jsonl")}
    assert len(coarse) == len(coarse_fresh) == 988
    assert set(coarse_fresh) == {row["episode_id"] for row in coarse.values()}
    result = []
    for sector in range(24):
        start = 15 * sector
        for split in ("train","validation","test"):
            pool = sorted(xy for xy,row in sites.items() if row["split"] == split)
            counts = quotas(split, sector)
            assert counts.sum() == len(pool)
            offsets = {}
            if start in (0,90,180,270):
                reusable = [xy for xy in pool if (xy,start) in coarse]
                for selected in rng.choice(len(reusable),size=int(counts[0]),replace=False):
                    offsets[reusable[selected]] = 0
                counts[0] = 0
            free = [xy for xy in pool if xy not in offsets]
            remaining = np.repeat(np.arange(15), counts)
            assert len(free) == len(remaining)
            offsets.update(zip(free, rng.permutation(remaining).tolist(), strict=True))
            for xy, offset in offsets.items():
                heading = start + offset
                old = coarse.get((xy,heading))
                position = f"balanced-q{round(xy[0]*8):02d}-{round(xy[1]*8):+03d}"
                result.append(dict(**sites[xy], episode_id=f"oakd119-{position}-y{heading:03d}",
                                   split_group=position, body_yaw_deg=heading,
                                   reuse_coarse_episode_id=old["episode_id"] if old else None))
    target_counts = Counter(row["body_yaw_deg"] for row in result)
    assert target_counts == {angle:64 for angle in range(360)}
    assert set(Counter(row["split_group"] for row in result).values()) == {24}
    assert len({row["episode_id"] for row in result}) == len(result) == 23040
    assert sum(row["reuse_coarse_episode_id"] is not None for row in result) == 256
    assert Counter(row["split"] for row in result) == {"train":17664,"validation":2496,"test":2880}
    result.sort(key=lambda row: (row["requested_center_xy"],row["body_yaw_deg"]))
    return result


def save(path, entries):
    pending = path.with_suffix(".pending")
    pending.write_text("".join(json.dumps(row,allow_nan=False) + "\n" for row in entries),encoding="utf-8")
    pending.replace(path)


if __name__ == "__main__":
    plan = balanced_plan()
    new = [row for row in plan if row["reuse_coarse_episode_id"] is None]
    order = np.random.default_rng(442360).permutation(len(new))
    save(HERE / "balanced360_targets.jsonl",plan)
    save(HERE / "balanced360_new_targets.jsonl",[new[i] for i in order])
    print(f"{len(plan)} planned, {len(new)} new, {len(plan)-len(new)} exact prior; "
          "960 sites x24 and 360 angles x64.")
