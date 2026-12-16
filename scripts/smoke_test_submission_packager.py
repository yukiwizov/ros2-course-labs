#!/usr/bin/env python3
"""Create a temporary Lab 10/30 ZIP and verify its source/report layout."""
import tempfile
from pathlib import Path
import zipfile
from package_submission import ROOT, build_archive, validate_final_project_evidence
import shutil


def main():
    with tempfile.TemporaryDirectory() as directory:
        workspace_root = Path(directory) / "workspace"
        source_folder = workspace_root / "10-30" / "src"
        source_folder.mkdir(parents=True)
        for package in ("robot_core", "robot_monitor", "robot_bringup"):
            shutil.copytree(ROOT / "labs/10-30-ros-graph" / package, source_folder / package)
        archive = build_archive("10-30", "TEST", "学生", Path(directory) / "out",
                                workspace_source_dir=workspace_root)
        with zipfile.ZipFile(archive) as zf:
            names = zf.namelist()
            assert any(name.endswith("/src/robot_core/setup.py") for name in names)
            assert any(name.endswith("/src/robot_monitor/setup.py") for name in names)
            assert any(name.endswith("/src/robot_bringup/package.xml") for name in names)
            assert any(name.endswith("/实验报告.md") for name in names)
            assert any(name.endswith("/提交前检查.md") for name in names)
            assert not any("/build/" in name or "/install/" in name or "/log/" in name
                           for name in names)
        evidence = Path(directory) / "evidence" / "10-30"
        evidence.mkdir(parents=True)
        for index in range(4):
            (evidence / f"{index}.png").write_bytes(b"test fixture")
        (evidence / "run.log").write_text("state=IDLE\n", encoding="utf-8")
        (evidence / "metrics.csv").write_text("trial,success\n1,true\n", encoding="utf-8")
        repeatability = evidence / "docking_repeatability"
        repeatability.mkdir()
        (repeatability / "trial_01_after.png").write_bytes(b"nested image fixture")
        (repeatability / "docking_repeatability.csv").write_text(
            "trial,success,dock_attempts\n1,true,2\n", encoding="utf-8")
        strict_archive = build_archive(
            "10-30", "TEST", "学生", Path(directory) / "strict",
            evidence_dir=Path(directory) / "evidence", strict=True)
        with zipfile.ZipFile(strict_archive) as zf:
            checklist = next(name for name in zf.namelist()
                             if name.endswith("/提交前检查.md"))
            assert "材料数量与本轮自动化证据检查通过" in zf.read(checklist).decode("utf-8")
            assert any(name.endswith("-run.log") for name in zf.namelist())
            assert any(name.endswith("-metrics.csv") for name in zf.namelist())
            assert any(name.endswith("-trial_01_after.png") for name in zf.namelist())
            assert any(name.endswith("-docking_repeatability.csv")
                       for name in zf.namelist())

        final_evidence_root = Path(directory) / "final-evidence"
        final_evidence = final_evidence_root / "final-project"
        final_evidence.mkdir(parents=True)
        assert not validate_final_project_evidence(final_evidence)[0]
        required_checks = (
            "three_station_nav2_inspection=PASSED",
            "visual_docking_A_B_C=PASSED",
            "return_to_start=PASSED",
            "docking_repeatability=PASSED",
            "external_action_cancel=PASSED",
            "concurrent_goal_rejection=PASSED",
            "scheduler_recovered_to_idle=PASSED",
        )
        (final_evidence / "inspection_metrics.txt").write_text(
            "\\n".join(required_checks) + "\\n", encoding="utf-8")
        (final_evidence / "inspection_success.log").write_text(
            "Completed 3 station(s); 0 issue(s). All checks passed.\\n",
            encoding="utf-8")
        final_repeatability = final_evidence / "docking_repeatability"
        final_repeatability.mkdir()
        (final_repeatability / "docking_repeatability_metrics.txt").write_text(
            "repeatability=PASS\\n"
            "max_position_spread_m=0.0640\\n"
            "max_yaw_spread_deg=4.095\\n"
            "perturbed_recovery_position_error_m=0.0476\\n"
            "perturbed_recovery_yaw_error_deg=1.850\\n",
            encoding="utf-8")
        assert validate_final_project_evidence(final_evidence)[0]

        final_archive = build_archive(
            "final-project", "23333", "ykkkk", Path(directory) / "final")
        with zipfile.ZipFile(final_archive) as zf:
            names = zf.namelist()
            final_checklist = next(name for name in names
                                   if name.endswith("/提交前检查.md"))
            assert "验收门槛未满足" in zf.read(final_checklist).decode("utf-8")
            assert any(name.endswith("/scripts/prepare_nav2_docking_params.py")
                       for name in names)
            assert any(name.endswith("/scripts/evaluate_docking_repeatability.py")
                       for name in names)
            assert any(name.endswith("/worlds/turtlebot3_docking.world")
                       for name in names)
            assert any(name.endswith("/启动说明.md") for name in names)
    print("Submission packager smoke test passed: clean lab and final-project archives.")


if __name__ == "__main__":
    main()
