#!/usr/bin/env python3
"""Smoke tests for final-project CLI station parsing."""

import math

from inspection_robot.cli import parse_stations


def main():
    names, poses = parse_stations(
        'A:1.0,2.0,0.0;B:-1.0,0.5,1.57079632679;C:0.0,-2.0,-1.57',
        'map')
    assert names == ['A', 'B', 'C']
    assert len(poses) == 3
    assert all(pose.header.frame_id == 'map' for pose in poses)
    assert math.isclose(poses[1].pose.orientation.z, math.sin(1.57079632679 / 2.0))
    assert math.isclose(poses[1].pose.orientation.w, math.cos(1.57079632679 / 2.0))

    for invalid in (
        'A:0,0,0;B:1,1,0',
        'A:0,0;B:1,1,0;C:2,2,0',
        'A:nan,0,0;B:1,1,0;C:2,2,0',
        'A:0,0,0;B:1,1,0;C:2,2,inf',
        'A:0,0,0;A:1,1,0;C:2,2,0',
    ):
        try:
            parse_stations(invalid, 'map')
        except ValueError:
            continue
        raise AssertionError(f'Invalid station specification was accepted: {invalid}')

    print('Inspection CLI smoke tests passed: station count, names, poses and validation.')


if __name__ == '__main__':
    main()
