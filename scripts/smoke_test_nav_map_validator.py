#!/usr/bin/env python3
"""Temporary-file tests for Nav2 map metadata and PGM validation."""
import tempfile
from pathlib import Path
import yaml
from validate_nav_map import inspect_pgm, validate_map_yaml


def expect_error(callback, fragment):
    try:
        callback()
    except ValueError as exc:
        assert fragment in str(exc), str(exc)
    else:
        raise AssertionError(f"expected validation failure containing {fragment!r}")


def main():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        path = root / "map.yaml"
        good = {"image": "map.pgm", "resolution": 0.05,
                "origin": [-1.0, -2.0, 0.0], "occupied_thresh": 0.65,
                "free_thresh": 0.25, "negate": 0}
        (root / "map.pgm").write_bytes(b"P5\n# course map\n2 1\n255\n\x00\xff")
        path.write_text(yaml.safe_dump(good), encoding="utf-8")
        result = validate_map_yaml(path)
        assert result[1] == (root / "map.pgm").resolve()
        assert result[2] == 0.05
        assert result[4] == ("P5", 2, 1, 255)
        (root / "map.pgm").write_text("P2\n2 2\n3\n0 1 2 3\n", encoding="ascii")
        assert inspect_pgm(root / "map.pgm") == ("P2", 2, 2, 3)
        (root / "map.pgm").write_bytes(b"P5\n1 1\n1023\n\x00\x01")
        assert inspect_pgm(root / "map.pgm") == ("P5", 1, 1, 1023)
        (root / "map.pgm").write_bytes(b"P5\n2 2\n255\n\x00")
        expect_error(lambda: inspect_pgm(root / "map.pgm"), "truncated")
        (root / "map.pgm").write_bytes(b"P5\n1 1\n15\n\xff")
        expect_error(lambda: inspect_pgm(root / "map.pgm"), "exceeds max value")
        bad = dict(good, image="missing.pgm")
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        expect_error(lambda: validate_map_yaml(path), "does not exist")
        (root / "map.pgm").write_bytes(b"P5\n1 1\n255\n\xff")
        bad = dict(good, free_thresh=0.8)
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        expect_error(lambda: validate_map_yaml(path), "free_thresh")
        bad = dict(good, origin=[0, 1])
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        expect_error(lambda: validate_map_yaml(path), "origin")
    print("Nav2 map validator smoke test passed: YAML, relative image, P2/P5 and truncation.")


if __name__ == "__main__":
    main()
