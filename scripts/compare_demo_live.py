#!/usr/bin/env python3
"""Compare active baseline with the on-disk demo on timestamp-paired frames.

Run in the sourced workspace alongside one active baseline simulation. This
evaluation-only script reads truth; the candidate receives sensor inputs only.
Neither the simulator nor the existing baseline is stopped by this script.
"""
import argparse
from collections import OrderedDict, defaultdict
import json
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix
from vision_msgs.msg import Detection3DArray
from baja_sim_interfaces.msg import RoadBoundaryArray
from baja_perception_sim.evaluation import (unpack, boundary_records, score_frame,
    score_boundary_frame, summarize, boundary_summary)
from baja_perception_sim.ros_utils import stamp_key
from baja_perception_sim.gazebo_runner import stop_group


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--scene', type=Path, default=Path('generated/current/scene/scene.json'))
    parser.add_argument('--output', type=Path, default=Path('generated/paired_demo'))
    args = parser.parse_args()
    if not 0 < args.seconds <= 3600:
        parser.error('--seconds must be in (0, 3600]')
    cfg = json.loads(args.scene.read_text())['config']['evaluation']
    args.output.mkdir(parents=True, exist_ok=True)
    prefix = f'/demo_comparison_{os.getpid()}'
    executable = Path(get_package_prefix('baja_demo_perception')) / 'lib/baja_demo_perception/perception'
    command = [str(executable), '--ros-args', '-p', 'use_sim_time:=true',
               '-r', f'__node:=candidate_{os.getpid()}',
               '-r', f'/perception/objects_3d:={prefix}/objects',
               '-r', f'/perception/road_boundaries:={prefix}/boundaries']
    rclpy.init()
    node = Node('paired_demo_evaluator')
    frames = OrderedDict()
    done = set()
    totals = {v: np.zeros(3, dtype=int) for v in ('baseline', 'candidate')}
    boundaries = {v: defaultdict(float) for v in totals}
    background_fp = {v: 0 for v in totals}
    received = defaultdict(int)

    def receive(msg, key):
        received[key] += 1
        stamp = stamp_key(msg.header.stamp)
        if stamp in done:
            return
        frame = frames.setdefault(stamp, {})
        frame[key] = msg
        while len(frames) > 512:
            frames.popitem(last=False)
        if len(frame) != 7:
            return
        truth, roi = unpack(frame['truth']), unpack(frame['roi'])
        lines = boundary_records(frame['truth_lines'])
        for version in totals:
            result = score_frame(unpack(frame[version]), truth, roi, cfg,
                                 [b['points'] for b in lines])
            totals[version] += result['objectness']
            background_fp[version] += result['boundary_band_false_positives']
            result = score_boundary_frame(boundary_records(frame[version+'_lines']), lines, cfg)
            for name, value in result.items():
                boundaries[version][name] += value
        done.add(stamp)
        frames.pop(stamp, None)

    topics = [('truth', '/ground_truth/eligible_objects', Detection3DArray),
              ('roi', '/ground_truth/roi_objects', Detection3DArray),
              ('truth_lines', '/ground_truth/road_boundaries', RoadBoundaryArray),
              ('baseline', '/perception/objects_3d', Detection3DArray),
              ('baseline_lines', '/perception/road_boundaries', RoadBoundaryArray),
              ('candidate', prefix+'/objects', Detection3DArray),
              ('candidate_lines', prefix+'/boundaries', RoadBoundaryArray)]
    for key, topic, kind in topics:
        node.create_subscription(kind, topic, lambda m, key=key: receive(m, key), 10)
    with (args.output/'candidate.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            start = time.monotonic()
            while time.monotonic()-start < args.seconds:
                if process.poll() is not None:
                    raise RuntimeError('Candidate exited; inspect candidate.log')
                rclpy.spin_once(node, timeout_sec=.2)
        finally:
            stop_group(process)
            node.destroy_node()
            rclpy.try_shutdown()
    report = {'paired_frames': len(done), 'unpaired_frames': len(frames),
              'received_messages': dict(received),
              'scope': 'Exact timestamp intersection only; excludes unpaired frames',
              'scene': str(args.scene), 'seconds': args.seconds, 'versions': {}}
    for version in totals:
        b = boundaries[version]
        report['versions'][version] = {
            'objects': summarize(*map(int, totals[version])),
            'boundary': boundary_summary(b['truth_points'], b['pred_points'], b['covered'], b['correct']),
            'boundary_false_positives': background_fp[version]}
    data = json.dumps(report, indent=2)
    (args.output/'comparison.json').write_text(data)
    print(data, flush=True)
    if not done:
        raise SystemExit('No paired frames: check simulation, publishers and ROS_DOMAIN_ID')


if __name__ == '__main__':
    main()
