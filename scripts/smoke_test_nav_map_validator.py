#!/usr/bin/env python3
"""Temporary-file tests for the Nav2 map metadata validator."""
import tempfile
from pathlib import Path

import yaml

from validate_nav_map import validate_map_yaml


def main():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
        good = {
            "image": "map.pgm",
            "resolution": 0.05,
            "origin": [-1.0, -2.0, 0.0],
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
            "negate": 0,
        }
        path = root / "map.yaml"
        path.write_text(yaml.safe_dump(good), encoding="utf-8")
        result = validate_map_yaml(path)
        assert result[1] == (root / "map.pgm").resolve()
        assert result[2] == 0.05

        bad = dict(good, image="missing.pgm")
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        try:
            validate_map_yaml(path)
        except ValueError as exc:
            assert "does not exist" in str(exc)
        else:
            raise AssertionError("missing map image should be rejected")

        bad = dict(good, free_thresh=0.8)
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        try:
            validate_map_yaml(path)
        except ValueError as exc:
            assert "free_thresh" in str(exc)
        else:
            raise AssertionError("invalid occupancy thresholds should be rejected")
    print("Nav2 map validator smoke test passed.")


if __name__ == "__main__":
    main()
