# ROS 2 Course Labs

A collection of ROS 2 Humble course experiments, source code, launch files, documentation, and verification notes.

## Environment

- Ubuntu 22.04
- ROS 2 Humble
- TurtleBot3 Waffle
- Gazebo Classic / Nav2 where required by the individual lab

## Repository structure

```text
.
├── docs/                 # Course-wide setup and experiment index
├── labs/
│   ├── 10-30-ros-graph/  # Workspaces, namespaces, topics, multi-robot graph
│   ├── 11-06-patrol/     # Custom service/action patrol controller
│   ├── 11-20-nav2/       # Map-based Nav2 launch wrapper
│   └── 11-27-followbot/  # Camera-based yellow-line follower
├── reports/              # Chinese report drafts and result checklists
└── scripts/              # Environment checks and helper scripts
```

## Current implementation status

- **10/30**: namespace-aware publisher/subscriber example and two-namespace launch file committed. Separate keyboard teleoperation is documented using `teleop_twist_keyboard`; verify the exact robot command topics against the course setup.
- **11/6**: `Patrol.action`, `SwitchMode.srv`, and a waypoint patrol controller with keyboard mode switching and safety timeouts committed.
- **11/20**: configurable launch wrapper around TurtleBot3 Navigation2 committed; map and assignment-specific parameters remain to be supplied by the course workflow.
- **11/27**: HSV yellow-line follower, debug image publishers, launch file, and safe-stop watchdog committed.

Chinese report drafts are in [reports/](reports/README.md). They intentionally leave personal details, measured results, and screenshots blank until the experiments are actually run.

See [docs/experiment-index.md](docs/experiment-index.md) for scope and verification state.

## Checks

GitHub Actions workflows are configured to:
- compile Python source files and validate ROS package XML;
- build the implemented ROS packages in an Ubuntu 22.04 / ROS 2 Humble colcon workspace.

The workflows have been added, but their run results must be checked before marking CI as passed. The Nav2 runtime dependency is skipped by CI because the wrapper can be source-built independently; Nav2 must still be installed to run the launch file.

For a local package-availability diagnostic:

```bash
bash scripts/check_environment.sh
```

## Verification policy

Each lab distinguishes between:
- source code implemented;
- build or static checks passed;
- runtime or simulation tested;
- evidence captured.

A check is not marked as passed unless it has actually been run and its result recorded. No simulation results or screenshots are fabricated.
