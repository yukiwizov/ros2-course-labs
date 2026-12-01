#!/usr/bin/env python3
"""Validate a Nav2 occupancy-grid YAML and its referenced image file."""
import argparse
import math
from pathlib import Path

import yaml


def validate_map_yaml(yaml_path):
    yaml_path = Path(yaml_path).expanduser().resolve()
    if not yaml_path.is_file():
        raise ValueError(f"map YAML does not exist: {yaml_path}")
    try:
        data = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"cannot read map YAML: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("map YAML root must be a mapping")

    image = data.get("image")
    if not isinstance(image, str) or not image.strip():
        raise ValueError("map YAML must contain a non-empty image path")
    image_path = Path(image).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    image_path = image_path.resolve()
    if not image_path.is_file():
        raise ValueError(f"referenced map image does not exist: {image_path}")

    resolution = data.get("resolution")
    if not isinstance(resolution, (int, float)) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution must be a finite positive number")

    origin = data.get("origin")
    if (not isinstance(origin, list) or len(origin) != 3
            or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in origin)):
        raise ValueError("origin must contain exactly three finite numbers")

    for key in ("occupied_thresh", "free_thresh"):
        value = data.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or not 0.0 <= value <= 1.0:
            raise ValueError(f"{key} must be a number between 0 and 1")
    if data["free_thresh"] >= data["occupied_thresh"]:
        raise ValueError("free_thresh must be lower than occupied_thresh")

    negate = data.get("negate", 0)
    if negate not in (0, 1, False, True):
        raise ValueError("negate must be 0 or 1")
    return yaml_path, image_path, float(resolution), tuple(float(v) for v in origin)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", help="Path to map.yaml")
    args = parser.parse_args()
    try:
        yaml_path, image_path, resolution, origin = validate_map_yaml(args.map_yaml)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"Map YAML: {yaml_path}")
    print(f"Map image: {image_path}")
    print(f"Resolution: {resolution} m/cell")
    print(f"Origin: {origin}")
    print("Map metadata and image reference are valid (image content not inspected).")


if __name__ == "__main__":
    main()
