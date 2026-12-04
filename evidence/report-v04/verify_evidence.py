"""Verify report evidence packages and rederive selected paired replay metrics."""
from collections import Counter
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

print("Checked source digests, frame archives, CV2/CV3/MLP paired scores and Pose replay timings.")

