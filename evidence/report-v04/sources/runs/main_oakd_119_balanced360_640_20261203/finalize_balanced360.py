"""Join actual native 640 observations and audit the Cartesian/heading design."""

from collections import Counter
import json
from pathlib import Path

from matplotlib import font_manager
from matplotlib.figure import Figure
import numpy as np


HERE = Path(__file__).resolve().parent
COARSE = HERE.parent / "main_oakd_119_uniform_exact640_20261203"
FIELDS = ("episode_id", "features", "uv_valid", "usable", "status", "ground_truth_xy",
          "image_path", "depth_packet", "timestamp_ns", "split", "split_neighborhood",
          "camera_forward_m", "bearing_deg", "body_yaw_deg")
SPLITS = (("train","训练","#177f76"),("validation","验证","#6659ad"),("test","测试","#bc4a66"))
INK = "#18364b"
MUTED = "#527084"
GRID = "#d9e5eb"


def read_rows(path):
    with path.open(encoding="utf-8-sig") as stream:
        return [json.loads(line) for line in stream]


def load_source(base, filename, expected):
    with np.load(base / filename, allow_pickle=False) as packet:
        assert (int(packet["native_camera_width"]),int(packet["native_camera_height"])) == (640,480)
        data = {key: packet[key] for key in FIELDS}
        config = {key: packet[key] for key in ("coco_order","channels","pose_model_sha256")}
    ids = {episode:i for i,episode in enumerate(data["episode_id"])}
    assert len(ids) == len(data["episode_id"]) == expected
    assert data["features"].shape == (expected,119) and data["uv_valid"].shape == (expected,17)
    assert np.isfinite(data["features"]).all() and np.isfinite(data["ground_truth_xy"]).all()
    assert np.isin(data["usable"],[True,False]).all()
    data["usable"] = data["usable"].astype(bool)
    return data,ids,config


def unified():
    plan = read_rows(HERE / "balanced360_targets.jsonl")
    new, new_ids, meta = load_source(HERE,"balanced360_new_features_640.npz",22784)
    old, old_ids, coarse_meta = load_source(COARSE,"uniform_exact_640_features.npz",988)
    for key in ("coco_order","channels","pose_model_sha256"):
        np.testing.assert_array_equal(meta[key],coarse_meta[key])
    expected_new = {row["episode_id"] for row in plan if row["reuse_coarse_episode_id"] is None}
    assert set(new_ids) == expected_new
    assert set(new_ids).isdisjoint(old_ids)
    rows = []
    for goal in plan:
        alias = goal["reuse_coarse_episode_id"]
        source, ids, origin = (old,old_ids,COARSE) if alias else (new,new_ids,HERE)
        i = ids[alias or goal["episode_id"]]
        row = {field: values[i] for field,values in source.items()}
        for k in ("split","split_neighborhood","body_yaw_deg"):
            assert goal[k] == row[k]
        np.testing.assert_allclose([goal["camera_forward_m"],goal["bearing_deg"]],
                                   [row["camera_forward_m"],row["bearing_deg"]],atol=1e-9,rtol=0)
        for key in ("image_path","depth_packet"):
            file = origin / str(row[key])
            assert file.is_file(),file
            # Resolve relative to its original run so the master does not duplicate raw pictures.
            row[key] = str(file.resolve())
        row.update(source_episode_id=row["episode_id"], episode_id=goal["episode_id"],
                   source_capture="existing_exact" if alias else "fresh_capture",
                   split_group=goal["split_group"], requested_center_xy=goal["requested_center_xy"])
        rows.append(row)
    data = {key: np.asarray([row[key] for row in rows]) for key in rows[0]}
    assert len(rows) == len(set(data["episode_id"])) == len(set(data["source_episode_id"])) == 23040
    assert Counter(data["body_yaw_deg"]) == {angle:64 for angle in range(360)}
    assert len(set(data["split_group"])) == 960 and set(Counter(data["split_group"]).values()) == {24}
    assert Counter(data["split"]) == {"train":17664,"validation":2496,"test":2880}
    assert Counter(data["source_capture"]) == {"fresh_capture":22784,"existing_exact":256}
    assert len({tuple(xy) for xy in data["requested_center_xy"]}) == 960
    assert np.array_equal(data["requested_center_xy"]*8,np.round(data["requested_center_xy"]*8))
    z = data["features"][:,3::7]
    assert np.array_equal(z>0,data["features"][:,6::7]==1) and (z>=0).all() and (z<=15).all()
    error = np.linalg.norm(data["ground_truth_xy"]-data["requested_center_xy"],axis=1)
    assert error.max() <= .006
    positions = set(map(tuple,data["requested_center_xy"]))
    assert all((x,-y) in positions for x,y in positions)
    full_usable_sites = {site for site,count in Counter(data["split_group"][data["usable"]]).items() if count==24}
    data["all_headings_usable_at_site"] = np.isin(data["split_group"],list(full_usable_sites))
    path = HERE / "balanced360_features_640.npz"
    temp = path.with_suffix(".pending.npz")
    np.savez_compressed(temp,**data,**meta, native_camera_width=640,native_camera_height=480)
    temp.replace(path)

    report = dict(
        captures=23040, fresh=22784, reused=256, sites=960, positions_per_heading=64,
        headings_per_site=24, commanded_xy_grid_m=.125, usable=int(data["usable"].sum()),
        usable_by_split=dict(Counter(data["split"][data["usable"]])),
        raw_by_split=dict(Counter(data["split"])), usable_by_heading=np.bincount(
            data["body_yaw_deg"][data["usable"]].astype(int),minlength=360).tolist(),
        detector_status=dict(Counter(data["status"])), sites_with_all_headings_usable=len(full_usable_sites),
        largest_actual_to_grid_mm=float(error.max()*1000.), max_usable_z_m=float(z.max()),
    )
    report_path = HERE / "balanced360_coverage_audit.json"
    report_path.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print({key:value for key,value in report.items() if key != "usable_by_heading"},flush=True)
    return data,report


def draw(data, report):
    base = font_manager.FontProperties(fname="C:/Windows/Fonts/msyh.ttc",size=10.5)
    bold = font_manager.FontProperties(fname="C:/Windows/Fonts/msyhbd.ttc")
    fig = Figure(figsize=(15.0,8.3),dpi=155,facecolor="#f5f8fa")
    fig.text(.055,.941,"360° 逐度均衡 · 12.5 cm 实采网格",fontsize=27,fontproperties=bold,color=INK)
    fig.text(.056,.880,"960 个站位 × 24 个朝向   /   每度 64 组   /   23,040 组原生 640×480",
             fontsize=13.5,fontproperties=base,color=MUTED)
    map_ax = fig.add_axes([.054,.155,.50,.626])
    yaw_ax = fig.add_axes([.627,.538,.331,.243])
    count_ax = fig.add_axes([.627,.155,.331,.216])
    for ax in (map_ax,yaw_ax,count_ax):
        ax.set_facecolor("white")
        ax.grid(color=GRID,lw=.72)
        ax.set_axisbelow(True)
        ax.tick_params(colors=MUTED,labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#c7d6dd")

    xy = data["ground_truth_xy"]
    for split,label,color in SPLITS:
        mask = data["split"] == split
        map_ax.scatter(xy[mask,1],xy[mask,0],s=4.1,c=color,alpha=.16,lw=0,
                       label=f"{label} · {mask.sum()//24} 站，{mask.sum():,} 组")
    _, once = np.unique(data["split_group"][~data["usable"]],return_index=True)
    incomplete = xy[~data["usable"]][once]
    if len(incomplete):
        map_ax.scatter(*incomplete[:,[1,0]].T,marker="x",s=15,color=INK,lw=.8,
                       label=f"有骨架漏检或多框 · {len(incomplete)} 站",zorder=4)
    map_ax.scatter(0,0,marker="^",c=INK,s=72)
    map_ax.annotate("小车",(0,0),xytext=(12,4),textcoords="offset points",fontproperties=base,color=INK)
    map_ax.set(xlim=(3.46,-3.46),ylim=(-.12,5.55),aspect="equal")
    map_ax.set_title("实测人体中心位置",loc="left",pad=12,fontproperties=bold,fontsize=17,color=INK)
    map_ax.set_xlabel("横向 Y（米，左侧为正）",fontproperties=base,color=INK)
    map_ax.set_ylabel("前向 X（米）",fontproperties=base,color=INK)
    map_ax.legend(loc="lower left",prop=base,framealpha=.98,edgecolor=GRID,labelcolor=INK)

    yaw_good = np.asarray(report["usable_by_heading"])
    floor = min(56,int(yaw_good.min())-1)
    yaw_ax.fill_between(np.arange(360),floor,yaw_good,step="mid",alpha=.12,color="#177f76")
    yaw_ax.step(np.arange(360),yaw_good,where="mid",color="#177f76",lw=1.1,label="有可用骨架")
    yaw_ax.axhline(64,color="#ba681f",lw=1.4,linestyle="--",label="原始采集 · 每度 64 组")
    yaw_ax.set(xlim=(0,359),ylim=(floor,65.3),xticks=(0,90,180,270,359))
    yaw_ax.set_title("0°–359° 逐度采集",loc="left",pad=12,fontproperties=bold,fontsize=16,color=INK)
    yaw_ax.set_xlabel("人体朝向（度）",fontproperties=base,color=INK)
    yaw_ax.set_ylabel("每度的组数",fontproperties=base,color=INK)
    yaw_ax.legend(loc="lower right",prop=base,framealpha=.98,edgecolor=GRID,labelcolor=INK)

    details = [("原网格精确复用",256,"#809faf"),
               ("此次采集",22784,"#177f76"),
               ("合计有可用骨架",report["usable"],"#6274aa")]
    count_ax.barh(np.arange(3),[v for _,v,_ in details],color=[c for _,_,c in details],height=.50)
    for i,(_,value,_) in enumerate(details):
        count_ax.text(value+400,i,f"{value:,}",va="center",color=INK,fontsize=10)
    count_ax.set_yticks(np.arange(3),[name for name,_,_ in details],fontproperties=base)
    count_ax.set(xlim=(0,26300),ylim=(2.55,-.55))
    count_ax.set_title("采集来源与可用数量",loc="left",pad=10,fontproperties=bold,fontsize=16,color=INK)
    count_ax.set_xlabel("位姿组数",fontproperties=base,color=INK)
    count_ax.grid(axis="y",visible=False)
    fig.text(.058,.058,(f"点位使用 Gazebo 实测中心，未吸附到计划网格。最大偏差 "
                        f"{report['largest_actual_to_grid_mm']:.2f} mm。同站朝向可能重叠。"),
             fontproperties=base,color=MUTED,fontsize=10)
    fig.savefig(HERE / "balanced360_coverage.png",dpi=155)


if __name__ == "__main__":
    draw(*unified())
