"""Build the actual Gazebo placements for the frozen native balanced-angle plan."""
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import numpy as np

DEPTH_EDGES = np.array([.65,1.43,2.15,2.75,3.36,4.,4.71,5.53])

def make_plan(vertices, prior_plan_path):
    path=Path(prior_plan_path)
    prior=[json.loads(line) for line in path.read_text(encoding="utf-8-sig").splitlines()]
    region_split={}
    for entry in prior:
        assert region_split.setdefault(entry["split_neighborhood"],entry["split"])==entry["split"]
    assert len(region_split)==56
    targets=[json.loads(line) for line in path.with_name("balanced360_new_targets.jsonl").read_text(encoding="utf-8-sig").splitlines()]
    assert len(targets)==len({r["episode_id"] for r in targets})==22784
    assert len({tuple(r["requested_center_xy"]) for r in targets})==960
    angles=Counter(r["body_yaw_deg"] for r in targets)
    assert all(angles[yaw]==64 for yaw in range(360) if yaw%90)
    assert sum(64-angles[yaw] for yaw in (0,90,180,270))==256
    assert set(r["split"] for r in targets)=={"train","validation","test"}
    offsets = {}
    plan=[]
    for r in targets:
        assert r["reuse_coarse_episode_id"] is None and r["mode"]=="clear"
        x,y=r["requested_center_xy"]
        ix,iy=int(round(x*8)),int(round(y*8))
        yaw=r["body_yaw_deg"]
        d=x+.0596
        bearing=math.degrees(math.atan2(y,d))
        half=float(np.interp(d,[.84,1.43,2.75,5.53],[18.,22.,27.,31.]))
        near_bin=int(np.searchsorted(DEPTH_EDGES,d,side="right")-1)
        horizontal=int(math.floor((bearing/half+1)*4))
        region=f"n{near_bin}-{horizontal}"
        group=f"balanced-q{ix:02d}-{iy:+03d}"
        assert 5<=ix<=42 and -26<=iy<=26 and x==ix/8 and y==iy/8
        assert int(yaw)==yaw and 0<=yaw<360
        assert -half<bearing<half and r["split_neighborhood"]==region and r["split"]==region_split[region]
        assert abs(r["camera_forward_m"]-d)<1e-9 and abs(r["bearing_deg"]-bearing)<1e-9
        assert r["episode_id"]==f"oakd119-{group}-y{yaw:03d}" and r["split_group"]==group
        angle=math.atan2(-y,-x)+math.radians(yaw)
        c,s=math.cos(angle),math.sin(angle)
        cloud=vertices[:,:2]@np.array([[c,s],[-s,c]])
        base_xy=np.asarray([x,y])-(cloud.min(0)+cloud.max(0))/2
        plan.append(dict(r,sample_stratum="uniform_balanced360_0125m",person_pose_world=[*base_xy.tolist(),0.,angle]))
    return plan
