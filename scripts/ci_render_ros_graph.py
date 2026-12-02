#!/usr/bin/env python3
"""Render the live ROS 2 node/topic graph discovered from DDS endpoints."""
import json
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node


def fqn(endpoint):
    namespace = endpoint.node_namespace.rstrip('/')
    return f'{namespace}/{endpoint.node_name}' if namespace else f'/{endpoint.node_name}'


def main():
    if len(sys.argv) != 2:
        raise SystemExit('usage: ci_render_ros_graph.py OUTPUT.png')
    rclpy.init()
    node = Node('ros_graph_evidence')
    try:
        deadline = time.monotonic() + 15.0
        topics = []
        while time.monotonic() < deadline:
            topics = node.get_topic_names_and_types()
            command_endpoints_ready = all(
                node.get_publishers_info_by_topic(topic)
                and node.get_subscriptions_info_by_topic(topic)
                for topic in ('/robot_1/cmd_vel', '/robot_2/cmd_vel'))
            if topics and command_endpoints_ready:
                time.sleep(0.5)
                break
            time.sleep(0.2)
        topic_rows = []
        node_names = set()
        for topic, types in sorted(topics):
            if topic in ('/rosout', '/parameter_events', '/clock'):
                continue
            publishers = sorted({fqn(ep) for ep in node.get_publishers_info_by_topic(topic)})
            subscribers = sorted({fqn(ep) for ep in node.get_subscriptions_info_by_topic(topic)})
            if not publishers and not subscribers:
                continue
            topic_rows.append((topic, types[0] if types else 'unknown', publishers, subscribers))
            node_names.update(publishers)
            node_names.update(subscribers)
        if not topic_rows:
            raise RuntimeError('DDS graph discovery returned no topic endpoints')
        dot = [
            'digraph ROS2 {',
            '  graph [rankdir=LR, bgcolor="white", pad="0.25", nodesep="0.45", ranksep="0.8", labelloc="t", label="10/30 Dual-Robot ROS 2 Communication Graph", fontsize=20, fontname="DejaVu Sans"];',
            '  node [fontname="DejaVu Sans", fontsize=11, style="rounded,filled", fillcolor="#eaf2f8", color="#34495e", penwidth=1.2];',
            '  edge [color="#566573", arrowsize=0.7, penwidth=1.2];',
        ]
        node_ids = {name: f'n{i}' for i, name in enumerate(sorted(node_names))}
        topic_ids = {topic: f't{i}' for i, (topic, *_rest) in enumerate(topic_rows)}
        for name, ident in node_ids.items():
            dot.append(f'  {ident} [shape=box, label={json.dumps(name, ensure_ascii=False)}];')
        for topic, msg_type, publishers, subscribers in topic_rows:
            ident = topic_ids[topic]
            label = f'{topic}\n{msg_type}'
            dot.append(f'  {ident} [shape=ellipse, fillcolor="#fcf3cf", label={json.dumps(label, ensure_ascii=False)}];')
            for publisher in publishers:
                dot.append(f'  {node_ids[publisher]} -> {ident};')
            for subscriber in subscribers:
                dot.append(f'  {ident} -> {node_ids[subscriber]};')
        dot.append('}')
        dot_path = sys.argv[1] + '.dot'
        with open(dot_path, 'w', encoding='utf-8') as handle:
            handle.write('\n'.join(dot) + '\n')
        subprocess.run(['dot', '-Tpng', '-Gdpi=160', dot_path, '-o', sys.argv[1]], check=True)
        print(f'ROS graph rendered from live DDS endpoints: {len(node_names)} nodes, {len(topic_rows)} topics.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
