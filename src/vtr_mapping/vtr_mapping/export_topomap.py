import argparse
import shutil
import tempfile
from pathlib import Path

import yaml

from .snapshot import validate_snapshot


def export_topomap(snapshot, destination):
    images = validate_snapshot(snapshot)
    destination = Path(destination).expanduser()
    if destination.resolve().is_relative_to(Path(snapshot).resolve()):
        raise ValueError("Choose an export directory outside the original map.")
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(f"Export destination already exists: {destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=".topomap-", dir=destination.parent))
    try:
        for index, image in enumerate(images):
            shutil.copyfile(image, staging / f"{index}.jpg")
        if destination.exists() or destination.is_symlink():
            raise FileExistsError(f"Export destination already exists: {destination}")
        staging.rename(destination)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    return len(images)


def main():
    parser = argparse.ArgumentParser(description="Export a VTR snapshot for Patrol JetBot.")
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    try:
        count = export_topomap(args.snapshot.expanduser(), args.destination)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f"Export failed: {exc}\n")
    print(f"Exported {count} images to {args.destination.expanduser()}")
