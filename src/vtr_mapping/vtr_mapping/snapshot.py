import csv
import re
import shutil
import tempfile
from pathlib import Path

import cv2
import yaml


NODE_FIELDS = ("node_id", "image_path", "capture_stamp_ns")


def snapshot_path(root, map_id, map_version):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", map_id):
        raise ValueError("Map ID must be 1-64 letters, digits, underscores or hyphens.")
    if not 0 < map_version <= 2**32 - 1:
        raise ValueError("Map version must be a positive uint32.")
    return Path(root).expanduser() / map_id / str(map_version)


def validate_snapshot(directory, expected_key=None):
    """Return image paths in node order after validating the versioned snapshot."""
    directory = Path(directory).resolve()
    with (directory / "metadata.yaml").open(encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)
    if not isinstance(metadata, dict) or metadata.get("schema_version") != 1:
        raise ValueError("Unsupported map schema version.")
    key = (metadata.get("map_id"), metadata.get("map_version"))
    if not isinstance(key[0], str) or type(key[1]) is not int:
        raise ValueError("Invalid map ID or version in metadata.")
    snapshot_path(directory, *key)
    if expected_key is not None and key != expected_key:
        raise ValueError("Map metadata does not match the requested snapshot.")
    profile = metadata.get("camera_profile")
    if (
        not metadata.get("capture_platform")
        or not isinstance(profile, dict)
        or not profile.get("source")
        or not isinstance(metadata.get("sampling_policy"), dict)
        or not isinstance(metadata.get("image_preprocessing"), dict)
    ):
        raise ValueError("Map metadata is incomplete.")

    paths = []
    seen_paths = set()
    last_stamp = 0
    with (directory / "nodes.csv").open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(NODE_FIELDS):
            raise ValueError("Unexpected nodes.csv columns.")
        for index, row in enumerate(reader):
            if row["node_id"] != str(index):
                raise ValueError("Node IDs must be consecutive starting at zero.")
            stamp = int(row["capture_stamp_ns"] or "0")
            if stamp <= last_stamp:
                raise ValueError("Node timestamps must be positive and increasing.")
            relative_path = Path(row["image_path"] or "")
            path = (directory / relative_path).resolve()
            if (
                relative_path.is_absolute()
                or ".." in relative_path.parts
                or relative_path.parts[:1] != ("images",)
                or not path.is_relative_to(directory / "images")
                or path in seen_paths
                or path.suffix.lower() not in (".jpg", ".jpeg")
            ):
                raise ValueError(f"Invalid or duplicate image path for node {index}.")
            if not path.is_file():
                raise ValueError(f"Missing image for node {index}: {relative_path}")
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] != (profile.get("height"), profile.get("width")):
                raise ValueError(f"Invalid image or unexpected dimensions at node {index}.")
            paths.append(path)
            seen_paths.add(path)
            last_stamp = stamp
    if not paths:
        raise ValueError("The map has no recorded frames.")
    return paths


class SnapshotWriter:
    def __init__(self, root, map_id, map_version, platform, camera_profile, interval_ns, quality):
        self.destination = snapshot_path(root, map_id, map_version)
        if self.destination.exists() or self.destination.is_symlink():
            raise FileExistsError(f"Snapshot already exists: {self.destination}")
        self.destination.parent.mkdir(parents=True, exist_ok=True)
        self.staging = Path(tempfile.mkdtemp(prefix=".teach-", dir=self.destination.parent))
        self.rows = []
        self.latest = None
        self.interval_ns = interval_ns
        self.quality = quality
        self.metadata = {
            "schema_version": 1,
            "map_id": map_id,
            "map_version": map_version,
            "capture_platform": platform,
            "camera_profile": {"source": camera_profile},
            "sampling_policy": {
                "min_interval_s": interval_ns / 1e9,
                "keep_first_and_last": True,
            },
            "image_preprocessing": {"source_encoding": "bgr8", "storage_encoding": "jpeg"},
        }
        try:
            (self.staging / "images").mkdir()
        except OSError:
            self.discard()
            raise

    def observe(self, stamp, frame, frame_id):
        if stamp <= 0 or (self.latest is not None and stamp <= self.latest[0]):
            return
        height, width = frame.shape[:2]
        profile = self.metadata["camera_profile"]
        if self.latest is None:
            profile.update(width=width, height=height, frame_id=frame_id)
        if (width, height, frame_id) != (profile["width"], profile["height"], profile["frame_id"]):
            raise ValueError("Camera dimensions or frame ID changed during Teach.")
        self.latest = (stamp, frame)
        if not self.rows or stamp - self.rows[-1][2] >= self.interval_ns:
            self._write_image(stamp, frame)

    def _write_image(self, stamp, frame):
        node_id = len(self.rows)
        relative_path = f"images/{node_id:06d}.jpg"
        if not cv2.imwrite(str(self.staging / relative_path), frame,
                           [cv2.IMWRITE_JPEG_QUALITY, self.quality]):
            raise OSError(f"Could not write {relative_path}.")
        self.rows.append((node_id, relative_path, stamp))

    def commit(self):
        if self.latest is None:
            raise ValueError("The map has no recorded frames.")
        if self.latest[0] > self.rows[-1][2]:
            self._write_image(*self.latest)
        with (self.staging / "metadata.yaml").open("w", encoding="utf-8") as stream:
            yaml.safe_dump(self.metadata, stream, sort_keys=False)
        with (self.staging / "nodes.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(NODE_FIELDS)
            writer.writerows(self.rows)
        validate_snapshot(self.staging, (self.metadata["map_id"], self.metadata["map_version"]))
        if self.destination.exists() or self.destination.is_symlink():
            raise FileExistsError(f"Snapshot already exists: {self.destination}")
        self.staging.rename(self.destination)
        return self.destination

    def discard(self):
        shutil.rmtree(self.staging, ignore_errors=True)
