#!/usr/bin/env python3
"""Build clean, per-lab submission ZIPs from this repository."""
import argparse
from pathlib import Path
import shutil
import re
import tempfile
import zipfile

from validate_nav_map import validate_map_yaml
from validate_rosbag import validate_bag

ROOT = Path(__file__).resolve().parents[1]
IGNORE = shutil.ignore_patterns("build", "install", "log", "__pycache__", ".pytest_cache", "*.pyc")
LABS = {
    "10-30": {"label": "10月30日-ROS2通信图",
              "packages": ["labs/10-30-ros-graph/robot_core",
                           "labs/10-30-ros-graph/robot_monitor",
                           "labs/10-30-ros-graph/robot_bringup"],
              "report": "reports/10-30-ros-graph-zh.md", "screenshots": 4,
              "map_required": False},
    "11-06": {"label": "11月6日-Service-Action巡逻",
              "packages": ["labs/11-06-patrol/patrol_interfaces",
                           "labs/11-06-patrol/patrol_robot"],
              "report": "reports/11-06-patrol-zh.md", "screenshots": 3,
              "map_required": False},
    "11-13": {"label": "11月13日-遥控避障离线建图",
              "packages": ["labs/11-13-teleop-wander/robot_lab"],
              "report": "reports/11-13-teleop-wander-mapping-zh.md", "screenshots": 4,
              "map_required": True},
    "11-20": {"label": "11月20日-Nav2自主导航",
              "packages": ["labs/11-20-nav2/course_nav2", "labs/11-20-nav2/robot_nav"],
              "report": "reports/11-20-nav2-zh.md", "screenshots": 4,
              "map_required": True},
    "11-27": {"label": "11月27日-Follow-bot视觉巡线",
              "packages": ["labs/11-27-followbot/visual_follow"],
              "report": "reports/11-27-followbot-zh.md", "screenshots": 4,
              "map_required": False},
    "final-project": {"label": "期末项目-自主巡检机器人与工位精对准",
                      "packages": ["final_ws/src/inspection_interfaces",
                                   "final_ws/src/inspection_robot"],
                      "report": "reports/final-project-inspection-zh.md",
                      "screenshots": 6, "map_required": False},
}


FINAL_PROJECT_REQUIRED_CHECKS = (
    "three_station_nav2_inspection=PASSED",
    "visual_docking_A_B_C=PASSED",
    "return_to_start=PASSED",
    "docking_repeatability=PASSED",
    "external_action_cancel=PASSED",
    "concurrent_goal_rejection=PASSED",
    "scheduler_recovered_to_idle=PASSED",
)


def validate_final_project_evidence(evidence_folder):
    """Require run-produced acceptance logs, not a report-text assertion."""
    if not evidence_folder or not evidence_folder.is_dir():
        return False, "缺少本轮运行证据目录"

    metrics_path = evidence_folder / "inspection_metrics.txt"
    if not metrics_path.is_file():
        return False, "缺少 inspection_metrics.txt（本轮集成验收未完整通过）"

    metrics_text = metrics_path.read_text(encoding="utf-8", errors="replace")
    missing = [marker for marker in FINAL_PROJECT_REQUIRED_CHECKS
               if marker not in metrics_text.splitlines()]
    if missing:
        return False, "集成验收指标未全部通过：" + ", ".join(missing)

    success_log = evidence_folder / "inspection_success.log"
    if not success_log.is_file() or (
        "Completed 3 station(s); 0 issue(s). All checks passed."
        not in success_log.read_text(encoding="utf-8", errors="replace")
    ):
        return False, "缺少三站零问题的 Action result 原始日志"

    repeatability_candidates = (
        evidence_folder / "docking_repeatability" / "docking_repeatability_metrics.txt",
        evidence_folder / "docking_repeatability.log",
    )
    repeatability_text = "\\n".join(
        item.read_text(encoding="utf-8", errors="replace")
        for item in repeatability_candidates if item.is_file()
    )
    required_repeatability = (
        "repeatability=PASS",
        "max_position_spread_m=",
        "max_yaw_spread_deg=",
        "perturbed_recovery_position_error_m=",
        "perturbed_recovery_yaw_error_deg=",
    )
    missing_repeatability = [marker for marker in required_repeatability
                             if marker not in repeatability_text]
    if missing_repeatability:
        return False, "缺少完整重复停靠/扰动恢复指标：" + ", ".join(missing_repeatability)

    return True, "本轮日志、三站 result、取消/并发和重复性指标均通过"


def build_archive(lab_key, student_id, name, output_dir, map_dir=None,
                  bag_dir=None, evidence_dir=None, strict=False,
                  workspace_source_dir=None):
    lab = LABS[lab_key]
    evidence_root = Path(evidence_dir).expanduser().resolve() if evidence_dir else None
    evidence_folder = evidence_root / lab_key if evidence_root else None
    evidence_files = sorted(
        (p for p in evidence_folder.rglob("*") if p.is_file()),
        key=lambda p: p.name,
    ) if evidence_folder and evidence_folder.is_dir() else []
    evidence_images = [
        p for p in evidence_files
        if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".webp")
    ]
    if strict and len(evidence_images) < lab["screenshots"]:
        raise ValueError(
            f"{lab_key} requires at least {lab['screenshots']} screenshot files"
        )
    report_path = ROOT / lab["report"]
    report_text = report_path.read_text(encoding="utf-8")
    report_for_check = re.sub(
        r"(?m)^\*\*(?:姓名|学号|实验日期)：\*\*（填写）\s*$",
        "",
        report_text,
    )
    unresolved = any(marker in report_for_check for marker in ("（填写）", "(填写)", "填写实际版本", "以实际环境为准", "待填写", "（待", "（仍需", "（记录", "（结合", "（插入真实截图"))
    if lab_key == "final-project":
        unresolved = unresolved or any(
            marker in report_for_check
            for marker in ("[待验证]", "[按实际", "[粘贴实际", "[待执行")
        )
    if strict and unresolved:
        raise ValueError(f"{lab_key} report still contains unfinished placeholders")

    workspace_root = Path(workspace_source_dir).expanduser().resolve() if workspace_source_dir else None
    workspace_entry = workspace_root / lab_key if workspace_root else None
    workspace_folder = (workspace_entry / "src" if workspace_entry and (workspace_entry / "src").is_dir()
                        else workspace_entry)

    map_files = []
    if map_dir and (lab["map_required"] or lab_key == "final-project"):
        map_root = Path(map_dir).expanduser().resolve()
        map_files = [map_root / "map.pgm", map_root / "map.yaml"]
        absent = [str(p) for p in map_files if not p.is_file()]
        if absent:
            raise ValueError("map files missing: " + ", ".join(absent))
        validate_map_yaml(map_files[1])
    source_complete = all((ROOT / package).is_dir() for package in lab["packages"])
    if strict and not source_complete:
        raise ValueError(f"{lab_key} is missing one or more required source packages in the repository")
    if strict and lab["map_required"] and not map_files:
        raise ValueError(f"{lab_key} requires --map-dir with real map.pgm and map.yaml")

    bag_root = None
    if bag_dir and lab_key == "11-13":
        bag_root = Path(bag_dir).expanduser().resolve()
        validate_bag(bag_root)
    if strict and lab_key == "11-13" and bag_root is None:
        raise ValueError("11-13 requires --bag-dir with the real recorded rosbag2 directory")

    output_dir = Path(output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{student_id}{name}-{lab_key}"
    with tempfile.TemporaryDirectory() as temporary:
        staging = Path(temporary) / stem
        source_names = {Path(package).name for package in lab["packages"]}
        if workspace_folder and workspace_folder.is_dir():
            shutil.copytree(workspace_folder, staging / "src", ignore=IGNORE)
            missing_packages = [name for name in source_names if not (staging / "src" / name).is_dir()]
            if missing_packages:
                raise ValueError("workspace source is missing required packages: " + ", ".join(missing_packages))
        else:
            (staging / "src").mkdir(parents=True)
            for package in lab["packages"]:
                source = ROOT / package
                if not source.is_dir():
                    raise ValueError(f"source package missing: {source}")
                shutil.copytree(source, staging / "src" / Path(package).name, ignore=IGNORE)
        shutil.copy2(report_path, staging / "实验报告.md")
        if lab_key == "final-project":
            shutil.copy2(ROOT / "final_ws/README.md", staging / "启动说明.md")
            shutil.copy2(ROOT / "docs/final-project-submission.md", staging / "交付说明.md")
            world_target = staging / "worlds"
            world_target.mkdir()
            shutil.copy2(ROOT / "final_ws/worlds/turtlebot3_docking.world",
                         world_target / "turtlebot3_docking.world")
            maps_target = staging / "maps"
            maps_target.mkdir()
            shutil.copy2(ROOT / "final_ws/maps/course_map.yaml",
                         maps_target / "course_map.yaml")
            shutil.copy2(ROOT / "final_ws/maps/course_map.pgm.gz.b64",
                         maps_target / "course_map.pgm.gz.b64")
            scripts_target = staging / "scripts"
            scripts_target.mkdir()
            shutil.copy2(ROOT / "scripts/evaluate_docking_repeatability.py",
                         scripts_target / "evaluate_docking_repeatability.py")
            shutil.copy2(ROOT / "scripts/prepare_nav2_docking_params.py",
                         scripts_target / "prepare_nav2_docking_params.py")
        if lab_key == "11-13":
            shutil.copy2(ROOT / "labs/11-13-teleop-wander/rosbag_qos.yaml", staging / "rosbag_qos.yaml")
        if lab_key == "11-27":
            assets = ROOT / "resources/11月27日实验/followbot_course"
            if assets.is_dir():
                shutil.copytree(assets, staging / "followbot_course", ignore=IGNORE)
        if map_files:
            target = staging / "mapping_artifacts"
            target.mkdir()
            for item in map_files:
                shutil.copy2(item, target / item.name)
        if bag_root:
            shutil.copytree(bag_root, staging / "rosbag", ignore=IGNORE)
        if evidence_files:
            target = staging / "evidence"
            target.mkdir()
            for index, item in enumerate(evidence_files, 1):
                shutil.copy2(item, target / f"{index:02d}-{item.name}")

        if lab_key == "final-project":
            submission_gate_passed, evidence_gate_message = (
                validate_final_project_evidence(evidence_folder)
            )
        else:
            submission_gate_passed = True
            evidence_gate_message = "不适用"
        gate_status = (
            "不适用" if lab_key != "final-project"
            else ("通过" if submission_gate_passed else "未通过")
        )
        complete = (len(evidence_images) >= lab["screenshots"]
                and (not lab["map_required"] or bool(map_files))
                and source_complete
                and (lab_key != "11-13" or bag_root is not None)
                and not unresolved
                and submission_gate_passed)
        status = ("材料数量与本轮自动化证据检查通过；仍需人工核对报告和真实结果" if complete
                  else "草稿：本轮验收门槛未满足或证据不足，不能直接作为最终作业提交")
        lines = [
            f"# {lab['label']} — 提交包检查", "",
            f"- 学号：{student_id}", f"- 姓名：{name}", f"- 状态：{status}",
            f"- 源码包：{len(lab['packages'])} 个", "- 报告：实验报告.md",
            f"- 截图：{len(evidence_images)} / 建议至少 {lab['screenshots']} 张",
            f"- 证据文件：{len(evidence_files)} 个（包含日志、CSV、参数和截图）",
            f"- 核心/选做验收门槛：{gate_status}",
            f"- 自动化证据核验：{evidence_gate_message}",
            f"- 地图附件：{'已包含并通过结构预检' if map_files else ('缺失' if lab['map_required'] else '本实验不要求')}",
            *(['- 课程地图源文件：已包含（按启动说明解码后使用）']
              if lab_key == "final-project" else []),
            "- 源码完整性：仓库中的全部必需功能包均已包含",
            *(["- Gazebo 世界文件：已包含", "- 启动说明和交付说明：已包含"]
              if lab_key == "final-project" else []),
            f"- rosbag：{'已包含并通过 metadata 预检' if bag_root else '未包含'}", "",
            "提交前填写报告个人信息；将待实测项目改成真实结果；核对截图、日志和压缩包内容。",
            "本工具不会生成或伪造地图、rosbag、Gazebo/RViz 截图或实验结果。",
        ]
        (staging / "提交前检查.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
        archive = output_dir / f"{stem}.zip"
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as zf:
            for item in staging.rglob("*"):
                if item.is_file():
                    zf.write(item, item.relative_to(staging.parent))
    return archive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--student-id", required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--lab", choices=["all", *LABS], default="all")
    parser.add_argument("--output-dir", default="dist")
    parser.add_argument("--map-dir", help="Directory containing real map.pgm and map.yaml")
    parser.add_argument("--bag-dir", help="Optional real rosbag2 directory for Lab 11/13")
    parser.add_argument("--evidence-dir", help="Directory with per-lab screenshot subfolders")
    parser.add_argument("--workspace-source-dir", help="Directory with per-lab source folders (11-13, 11-20, 11-27)")
    parser.add_argument("--strict", action="store_true",
                        help="Fail unless required map and minimum evidence files are supplied")
    args = parser.parse_args()
    selected = list(LABS) if args.lab == "all" else [args.lab]
    for lab_key in selected:
        archive = build_archive(lab_key, args.student_id, args.name, args.output_dir,
                                args.map_dir, args.bag_dir, args.evidence_dir, args.strict,
                                args.workspace_source_dir)
        print(archive)


if __name__ == "__main__":
    main()
