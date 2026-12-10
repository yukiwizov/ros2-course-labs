#!/usr/bin/env python3
"""Create a Nav2 parameter file with tighter pre-docking goal tolerances.

The stock TurtleBot3 goal checker accepts a 0.25 m / 0.25 rad error, which is
too loose for a visual docking task. This helper preserves the installed
TurtleBot3 configuration and only overrides the goal checker tolerances.
"""
import argparse
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="Installed TurtleBot3 Nav2 YAML")
    parser.add_argument("--output", required=True, help="Generated docking Nav2 YAML")
    parser.add_argument("--xy-goal-tolerance", type=float, default=0.02)
    parser.add_argument("--yaw-goal-tolerance", type=float, default=0.03)
    args = parser.parse_args()

    if args.xy_goal_tolerance <= 0 or args.yaw_goal_tolerance <= 0:
        parser.error("goal tolerances must be positive")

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

    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(params, stream, sort_keys=False)

    print(
        "Generated Nav2 docking parameters: "
        f"xy_goal_tolerance={args.xy_goal_tolerance:.3f} m, "
        f"yaw_goal_tolerance={args.yaw_goal_tolerance:.3f} rad"
    )


if __name__ == "__main__":
    main()
