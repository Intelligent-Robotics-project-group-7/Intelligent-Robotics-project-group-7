"""Verify report evidence packages and rederive selected paired replay metrics."""
from hashlib import sha256
from pathlib import Path
import json
from statistics import mean, median
from zipfile import ZipFile

here = Path(__file__).resolve().parent
manifest = json.loads((here / "checksums.json").read_text(encoding="utf-8"))

def checksum(file):
    h = sha256()
    while block := file.read(1024 * 1024):
        h.update(block)
    return h.hexdigest()

for name, meta in manifest["source_entries"].items():
    with (here / "sources" / name).open("rb") as f:
        assert checksum(f) == meta["sha256"], name
for group, archive in manifest["archives"].items():
    path = here / archive["zip"]
    with path.open("rb") as f:
        assert checksum(f) == archive["sha256"], group
    with ZipFile(path) as z:
        assert set(z.namelist()) == set(archive["entries"]), group
        for member, meta in archive["entries"].items():
            with z.open(member) as f:
                assert checksum(f) == meta["sha256"], member

with ZipFile(here / manifest["archives"]["oakd-paired-replays"]["zip"]) as z:
    prefix = "runs/report_v04_geometry_extreme_near_20261204/"
    standing = [json.loads(x) for x in z.read(prefix + "standing.jsonl").splitlines()]
    close = [json.loads(x) for x in z.read(prefix + "near.jsonl").splitlines()]
    assert len(standing) == 384 and len(close) == 1946
    expected = {("x", 320): [28.43, 3.58, 3.39], ("n", 320): [31.97, 3.69, 3.54],
                ("x", 640): [16.59, 3.71, 3.30], ("n", 640): [16.50, 3.72, 3.11]}
    for (label, width), means in expected.items():
        frames = [r for r in standing if r["label"] == label and r["width"] == width]
        assert len(frames) == 96
        measured = [round(mean(r["result"][method]["error_cm"] for r in frames), 2)
                    for method in ("box_center", "leg_center", "mlp")]
        assert measured == means, (label, width, measured)
    for label, n_valid, n_leg, box, mlp in (("x",146,0,1222.70,15.37), ("n",152,1,1746.07,28.83)):
        frames = [r for r in close if r["label"] == label and r["forward_m"] < 0.8]
        pairs = [r for r in frames if r["result"]["box_center"]["status"] == r["result"]["mlp"]["status"] == "valid"]
        assert len(frames) == 222 and len(pairs) == n_valid
        assert sum(r["result"]["leg_center"]["status"] == "valid" for r in frames) == n_leg
        pairs_means = [round(mean(r["result"][method]["error_cm"] for r in pairs), 2)
                       for method in ("box_center", "mlp")]
        assert pairs_means == [box, mlp]
    pose_records = [json.loads(x) for x in z.read("runs/pose26n_vs_pose26x_oakd96_20261204/pose26x_frames.jsonl").splitlines()]
    stock = [r for r in pose_records if r["width"] == 320]
    assert len(stock) == 96
    assert round(mean(r["cpu_ns"] for r in stock) / 1e6, 1) == 1615.7
    assert round(median(r["detector_ns"] for r in stock) / 1e6, 2) == 821.69

if "occlusion-holdout-and-mode2-checks" in manifest["archives"]:
    archive = manifest["archives"]["occlusion-holdout-and-mode2-checks"]["zip"]
    with ZipFile(here / archive) as z:
        stereo = json.loads(z.read("robotcv3-localization-experiments/mlp119/learned_occlusion_v1/evaluation/metrics.json"))["datasets"]
        dynamic = stereo["dynamic"]["box_reference_occluded_19"]["paired"]
        wide = stereo["wide"]["wide_all"]["paired"]
        for report, expected in ((dynamic, [21.07, 11.02]), (wide, [4.90, 6.13])):
            assert [round(report[k]["average"]["xy_mean_cm"], 2)
                    for k in ("raw_clear", "learned_raw")] == expected
        resolution = json.loads(z.read("runs/main_oakd_119_all640_20261203/all640_test_metrics.json"))
        outcomes = resolution["metrics"]["overall"]["models"]
        assert [round(outcomes[k]["xy_mean_cm"],2)
                for k in ("native119_dense_selected320","native119_all640")] == [7.58, 5.75]
        handoff = json.loads(z.read("runs/main_mlp_fresh_stock_20261204/fresh_stock_frame00.parity.json"))
        assert [round(x,3) for x in handoff["online_track_base_xyz_m"][:2]] == [2.966, .537]
        assert handoff["maximum_online_vs_pytorch_offset_m"] < 1e-6

print("Checked source digests, frame archives, CV2/CV3/MLP paired scores and Pose replay timings.")

