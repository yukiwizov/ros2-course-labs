# ROS 2 Course Labs

A collection of ROS 2 Humble course experiments, source code, launch files, documentation, and verification notes.

## Environment

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic where required by the individual lab

## Repository structure

```text
.
├── docs/                 # Course-wide setup and experiment index
├── labs/                 # Individual experiments
├── scripts/              # Environment checks and helper scripts
└── README.md
```

## Experiments

The experiment list and implementation status will be recorded in [docs/experiment-index.md](docs/experiment-index.md). Only requirements confirmed from the course handouts will be treated as authoritative.

## Verification policy

Each lab will distinguish between:
- source code implemented;
- build or static checks passed;
- runtime or simulation tested;
- evidence captured.

A check is not marked as passed unless it has actually been run and its result recorded.

## Current status

Repository scaffold initialized. Detailed lab requirements are being collected before implementing the remaining experiments.
