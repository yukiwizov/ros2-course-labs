#!/usr/bin/env python3
"""Create a temporary Lab 10/30 ZIP and verify its source/report layout."""
import tempfile
from pathlib import Path
import zipfile
from package_submission import build_archive


def main():
    with tempfile.TemporaryDirectory() as directory:
        archive = build_archive("10-30", "TEST", "学生", Path(directory) / "out")
        with zipfile.ZipFile(archive) as zf:
            names = zf.namelist()
            assert any(name.endswith("/src/robot_core/setup.py") for name in names)
            assert any(name.endswith("/src/robot_bringup/package.xml") for name in names)
            assert any(name.endswith("/实验报告.md") for name in names)
            assert any(name.endswith("/提交前检查.md") for name in names)
            assert not any("/build/" in name or "/install/" in name or "/log/" in name
                           for name in names)
    print("Submission packager smoke test passed: clean source and report archive.")


if __name__ == "__main__":
    main()
