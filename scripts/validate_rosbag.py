#!/usr/bin/env python3
"""Validate a ROS 2 bag metadata.yaml for the Lab 11/13 SLAM replay topics."""
import argparse
from pathlib import Path
import yaml

REQUIRED_TOPICS = {
    "/scan": "sensor_msgs/msg/LaserScan",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/tf_static": "tf2_msgs/msg/TFMessage",
    "/odom": "nav_msgs/msg/Odometry",
}


def validate_bag(bag_path):
    path = Path(bag_path).expanduser().resolve()
    metadata_path = path if path.is_file() else path / "metadata.yaml"
    if not metadata_path.is_file():
        raise ValueError(f"rosbag metadata.yaml not found: {metadata_path}")
    try:
        data = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"cannot read rosbag metadata: {exc}") from exc
    info = data.get("rosbag2_bagfile_information") if isinstance(data, dict) else None
    if not isinstance(info, dict):
        raise ValueError("metadata.yaml has no rosbag2_bagfile_information mapping")
    topics = {}
    for entry in info.get("topics_with_message_count", []):
        metadata = entry.get("topic_metadata", {})
        name = metadata.get("name")
        if name:
            topics[name] = (metadata.get("type"), entry.get("message_count", 0))
    missing = [name for name in REQUIRED_TOPICS if name not in topics]
    if missing:
        raise ValueError("required topics missing: " + ", ".join(missing))
    for name, expected_type in REQUIRED_TOPICS.items():
        actual_type, count = topics[name]
        if actual_type != expected_type:
            raise ValueError(f"{name} has type {actual_type!r}; expected {expected_type}")
        if not isinstance(count, int) or count <= 0:
            raise ValueError(f"{name} has no recorded messages")
    total = info.get("message_count", 0)
    if not isinstance(total, int) or total <= 0:
        raise ValueError("rosbag metadata reports no messages")
    relative_files = info.get("relative_file_paths", [])
    if not relative_files:
        raise ValueError("rosbag metadata has no relative_file_paths")
    missing_files = [str(metadata_path.parent / item) for item in relative_files
                     if not (metadata_path.parent / item).is_file()]
    if missing_files:
        raise ValueError("rosbag data files missing: " + ", ".join(missing_files))
    return metadata_path, total, topics, relative_files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="Rosbag2 directory or metadata.yaml path")
    args = parser.parse_args()
    try:
        metadata, total, topics, files = validate_bag(args.bag)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"Metadata: {metadata}")
    print(f"Total messages: {total}")
    for name, (msg_type, count) in topics.items():
        print(f"{name}: {msg_type} ({count} messages)")
    print(f"Data files: {', '.join(files)}")
    print("Bag structure matches the Lab 11/13 topic checklist; replay still needs runtime verification.")


if __name__ == "__main__":
    main()
