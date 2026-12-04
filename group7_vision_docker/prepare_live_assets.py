"""ZH: 只准备现有相机联调所需的模型和固定源码，保留已有编辑。
EN: Prepare only the live-camera model and pinned source, preserving existing edits.
"""

import hashlib
import json
from pathlib import Path, PurePosixPath
import sys
import tarfile
import time
import urllib.request


root = Path(sys.argv[1] if len(sys.argv) > 1 else "/workspace").resolve()
sys.path.insert(0, str(root / "scripts"))
from person_models import download_model  # noqa: E402

# ZH: 复用原模型工具的校验与缓存，仅下载 YOLO26n。
# EN: Reuse the original model helper/checksum/cache for YOLO26n only.
model = download_model("yolo26n", root=root)
lock = json.loads((root / "config/phase2_assets.lock.json").read_text(encoding="utf-8"))
source = next(item for item in lock["files"]
              if item["path"] == "downloads/phase2/source/yolo_ros.tar.gz")
archive_path = root / source["path"]
archive_path.parent.mkdir(parents=True, exist_ok=True)

if not archive_path.exists():
    temporary = archive_path.with_name(archive_path.name + ".part")
    for attempt in range(3):
        try:
            request = urllib.request.Request(source["url"],
                                            headers={"User-Agent": "Group7-Live-Perception/1.0"})
            with urllib.request.urlopen(request, timeout=90) as response, temporary.open("wb") as stream:
                while chunk := response.read(1024 * 1024):
                    stream.write(chunk)
            if hashlib.sha256(temporary.read_bytes()).hexdigest() != source["sha256"]:
                raise ValueError("Source download checksum mismatch")
            temporary.replace(archive_path)
            break
        except OSError:
            temporary.unlink(missing_ok=True)
            if attempt == 2:
                raise
            time.sleep(2 * (attempt + 1))

digest = hashlib.sha256(archive_path.read_bytes()).hexdigest()
if digest != source["sha256"]:
    raise ValueError("Existing source archive checksum mismatch: " + str(archive_path))

destination = root / "research_ws/src/yolo_ros"
destination.mkdir(parents=True, exist_ok=True)
with tarfile.open(archive_path, "r:gz") as archive:
    members = []
    for member in archive.getmembers():
        parts = PurePosixPath(member.name).parts[1:]
        if not parts:
            continue
        relative = PurePosixPath(*parts)
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("Unsafe source archive member")
        member.name = relative.as_posix()
        target = destination / member.name
        # ZH: 与原下载脚本一致，发现已有源码被修改时停止而非覆盖。
        # EN: Like the original downloader, stop rather than overwrite edited source.
        if member.isfile() and target.exists():
            if target.read_bytes() != archive.extractfile(member).read():
                raise ValueError("Existing upstream source differs; preserving edits: " + str(target))
        members.append(member)
    archive.extractall(destination, members=members, filter="data")

record = {"model_id": "yolo26n", "model_path": str(model),
          "source_url": source["url"], "source_sha256": digest,
          "scope": "live_camera_only"}
(root / "downloads/group7_live_assets.json").write_text(
    json.dumps(record, indent=2) + "\n", encoding="utf-8")
print(json.dumps(record), flush=True)
