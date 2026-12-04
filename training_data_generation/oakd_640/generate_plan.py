"""Generate the original balanced OAK-D placements or the capped near-wall supplement."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from near_schedule import near_plan
from prepare_actor import read_vertices

HERE = Path(__file__).resolve().parent
DEPTH_EDGES = [.65, 1.43, 2.15, 2.75, 3.36, 4., 4.71, 5.53]


def grid_sites(zones):
    sites = {}
    for ix in range(5, 43):
        x = ix / 8
        forward = x + .0596
        half = np.interp(forward, [.84, 1.43, 2.75, 5.53], [18., 22., 27., 31.])
        radial = np.searchsorted(DEPTH_EDGES, forward, side="right") - 1
        for iy in range(-26, 27):
            y = iy / 8
            bearing = float(np.degrees(np.arctan2(y, forward)))
            if abs(bearing) >= half:
                continue
            neighborhood = f"n{radial}-{math.floor((bearing/half+1)*4)}"
            sites[(x, y)] = dict(split_neighborhood=neighborhood, split=zones[neighborhood],
                                 mode="clear", requested_center_xy=[x, y],
                                 camera_forward_m=forward, bearing_deg=bearing)
    assert len(sites) == 960
    return sites


def coarse_alias(xy, heading):
    # The earlier 25 cm sweep covered Y symmetrically from X = 0.75 m onward.
    x, y = (value * 4 for value in xy)
    if heading % 90 or x < 3 or not (x.is_integer() and y.is_integer()):
        return None
    return f"oakd119-uniform-q{int(x):02d}-{int(y):+03d}-y{heading:03d}"


def balanced_plan(vertices, zones):
    rng = np.random.default_rng(441360)
    sites = grid_sites(zones)
    rows = []
    for sector in range(24):
        start = 15 * sector
        for split, base_quota, adjustment in (("train", 49, 1), ("validation", 7, -1), ("test", 8, 0)):
            pool = sorted(xy for xy, site in sites.items() if site["split"] == split)
            quotas = np.full(15, base_quota, dtype=int)
            quotas[(7*sector+3) % 15] += adjustment
            offsets = {}
            if start % 90 == 0:
                reusable = [xy for xy in pool if coarse_alias(xy, start)]
                for index in rng.choice(len(reusable), size=int(quotas[0]), replace=False):
                    offsets[reusable[index]] = 0
                quotas[0] = 0
            remaining = np.repeat(np.arange(15), quotas)
            free = [xy for xy in pool if xy not in offsets]
            offsets.update(zip(free, rng.permutation(remaining).tolist(), strict=True))
            for xy, offset in offsets.items():
                heading = start + offset
                group = f"balanced-q{round(xy[0]*8):02d}-{round(xy[1]*8):+03d}"
                yaw = math.atan2(-xy[1], -xy[0]) + math.radians(heading)
                c, s = math.cos(yaw), math.sin(yaw)
                cloud = vertices[:, :2] @ np.array([[c, s], [-s, c]])
                origin = np.asarray(xy) - (cloud.min(0) + cloud.max(0))/2
                rows.append(dict(**sites[xy], episode_id=f"oakd119-{group}-y{heading:03d}",
                                 split_group=group, body_yaw_deg=heading,
                                 reuse_coarse_episode_id=coarse_alias(xy, heading),
                                 sample_stratum="uniform_balanced360_0125m",
                                 person_pose_world=[*origin.tolist(), 0., yaw]))
    assert Counter(r["body_yaw_deg"] for r in rows) == {angle:64 for angle in range(360)}
    rows.sort(key=lambda r: (r["requested_center_xy"], r["body_yaw_deg"]))
    fresh = [r for r in rows if r["reuse_coarse_episode_id"] is None]
    reused = [r for r in rows if r["reuse_coarse_episode_id"] is not None]
    assert len(fresh) == 22784 and len(reused) == 256
    order = np.random.default_rng(442360).permutation(len(fresh))
    return [fresh[i] for i in order] + reused


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("preset", choices=["balanced", "near"])
    parser.add_argument("--actor-dir", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path, help="JSONL plan path")
    parser.add_argument("--split", choices=["train", "validation", "test", "published", "all"],
                        default="published", help="Published splits are train and validation")
    parser.add_argument("--limit", type=int, help="Use a prefix of this split for a smoke test")
    args = parser.parse_args()
    if args.limit is not None and args.limit < 1:
        parser.error("--limit must be positive")
    zones = json.loads((HERE / "spatial_splits.json").read_text(encoding="utf-8"))
    vertices = read_vertices(args.actor_dir)
    rows = (balanced_plan if args.preset == "balanced" else near_plan)(vertices, zones)
    if args.split != "all":
        allowed = {"train", "validation"} if args.split == "published" else {args.split}
        rows = [r for r in rows if r["split"] in allowed]
    rows = rows[:args.limit]
    if not rows:
        parser.error(f"Preset {args.preset!r} has no {args.split!r} rows")
    data = "".join(json.dumps(r, allow_nan=False) + "\n" for r in rows).encode("utf-8")
    if args.output.exists() and args.output.read_bytes() != data:
        parser.error("The destination contains a different plan. Use a fresh output directory.")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not args.output.exists():
        pending = args.output.with_suffix(".pending")
        pending.write_bytes(data)
        pending.replace(args.output)
    print(f"{len(rows)} {args.preset} poses: {dict(Counter(r['split'] for r in rows))}")


if __name__ == "__main__":
    main()
