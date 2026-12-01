#!/usr/bin/env python3
"""Synthetic metadata tests for the Lab 11/13 rosbag preflight checker."""
import tempfile
from pathlib import Path
import yaml
from validate_rosbag import REQUIRED_TOPICS, validate_bag

QOS_FILE = Path(__file__).resolve().parents[1] / "labs/11-13-teleop-wander/rosbag_qos.yaml"


def main():
    qos = yaml.safe_load(QOS_FILE.read_text(encoding="utf-8"))
    assert qos["/tf_static"]["durability"] == "transient_local"
    assert qos["/scan"]["reliability"] == "best_effort"
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root / "scan_demo_0.db3").write_bytes(b"synthetic test fixture")
        topics = [{
            "topic_metadata": {"name": name, "type": msg_type,
                               "serialization_format": "cdr"},
            "message_count": 1,
        } for name, msg_type in REQUIRED_TOPICS.items()]
        metadata = {"rosbag2_bagfile_information": {
            "message_count": len(topics),
            "topics_with_message_count": topics,
            "relative_file_paths": ["scan_demo_0.db3"],
            "storage_identifier": "sqlite3",
        }}
        meta_path = root / "metadata.yaml"
        meta_path.write_text(yaml.safe_dump(metadata), encoding="utf-8")
        result = validate_bag(root)
        assert result[1] == 4
        assert set(result[2]) == set(REQUIRED_TOPICS)
        broken = yaml.safe_load(meta_path.read_text())
        broken["rosbag2_bagfile_information"]["topics_with_message_count"].pop()
        meta_path.write_text(yaml.safe_dump(broken), encoding="utf-8")
        try:
            validate_bag(root)
        except ValueError as exc:
            assert "required topics missing" in str(exc)
        else:
            raise AssertionError("missing required topic should be rejected")
    print("Rosbag validator smoke test passed: required topics, types, counts and data file.")


if __name__ == "__main__":
    main()
