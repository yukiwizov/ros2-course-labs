#!/usr/bin/env python3
"""Create Nav2 parameters for repeatable visual docking.

The stock TurtleBot3 goal checker accepts a 0.25 m / 0.25 rad error, which is
too loose for a visual docking task. AMCL's stock 0.25 m / 0.2 rad update
thresholds can also leave /amcl_pose stale during small docking corrections.
This helper tightens the goal checker and asks AMCL to update at smaller
increments so the evaluator can measure the post-docking map pose.
"""
import argparse
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="Installed TurtleBot3 Nav2 YAML")
    parser.add_argument("--output", required=True, help="Generated docking Nav2 YAML")
    parser.add_argument("--xy-goal-tolerance", type=float, default=0.05)
    parser.add_argument("--yaw-goal-tolerance", type=float, default=0.05)
    parser.add_argument(
        "--amcl-update-min-distance", type=float, default=0.02,
        help="AMCL travel threshold for publishing a refreshed localization")
    parser.add_argument(
        "--amcl-update-min-angle", type=float, default=0.02,
        help="AMCL angular threshold in radians for refreshing localization")
    args = parser.parse_args()

    if (args.xy_goal_tolerance <= 0 or args.yaw_goal_tolerance <= 0
            or args.amcl_update_min_distance <= 0
            or args.amcl_update_min_angle <= 0):
        parser.error("goal and AMCL update tolerances must be positive")

    source = Path(args.input)
    destination = Path(args.output)
    with source.open("r", encoding="utf-8") as stream:
        params = yaml.safe_load(stream)

    try:
        checker = params["controller_server"]["ros__parameters"]["general_goal_checker"]
    except (KeyError, TypeError) as exc:
        raise SystemExit(
            "Input YAML does not contain controller_server.general_goal_checker."
        ) from exc

    checker["xy_goal_tolerance"] = float(args.xy_goal_tolerance)
    checker["yaw_goal_tolerance"] = float(args.yaw_goal_tolerance)

    try:
        amcl = params["amcl"]["ros__parameters"]
    except (KeyError, TypeError) as exc:
        raise SystemExit("Input YAML does not contain amcl.ros__parameters.") from exc
    amcl["update_min_d"] = float(args.amcl_update_min_distance)
    amcl["update_min_a"] = float(args.amcl_update_min_angle)

    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(params, stream, sort_keys=False)

    print(
        "Generated Nav2 docking parameters: "
        f"xy_goal_tolerance={args.xy_goal_tolerance:.3f} m, "
        f"yaw_goal_tolerance={args.yaw_goal_tolerance:.3f} rad, "
        f"amcl.update_min_d={args.amcl_update_min_distance:.3f} m, "
        f"amcl.update_min_a={args.amcl_update_min_angle:.3f} rad"
    )


if __name__ == "__main__":
    main()
