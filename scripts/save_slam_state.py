#!/usr/bin/env python3
"""Save occupancy map and reusable pose graph from a running SLAM session."""
import argparse
import json
from pathlib import Path
import time
import subprocess

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from slam_toolbox.srv import SerializePoseGraph


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--min-sim-time',type=float,default=0.)
    parser.add_argument('--timeout',type=float,default=60.)
    args=parser.parse_args()
    output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
    rclpy.init();node=Node('save_baja_slam_state');stamp=[0.]
    def odom(msg):stamp[0]=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    node.create_subscription(Odometry,'/slam/odom',odom,10)
    try:
        start=time.monotonic()
        while (stamp[0]<=0 or stamp[0]<args.min_sim_time) and time.monotonic()-start<args.timeout:
            rclpy.spin_once(node,timeout_sec=.2)
        if stamp[0]<=0 or stamp[0]<args.min_sim_time:raise RuntimeError('Timed out waiting for simulation')
        report={'sim_seconds':stamp[0]}
        # Upstream SaveMap shells out to the default /map topic and does not
        # forward our /slam/map remapping. Explicitly select the mapped topic.
        with (output/'map_saver.log').open('w') as log:
            saved=subprocess.run(['ros2','run','nav2_map_server','map_saver_cli',
                '-t','/slam/map','-f',str(output/'occupancy'),'--ros-args',
                '-p','map_subscribe_transient_local:=true',
                # PGM unknown=205 has occupancy 50/255 (~0.19608).
                # The default free threshold 0.25 reloads it as free.
                '-p','free_thresh_default:=0.196','-p','occupied_thresh_default:=0.65'],stdout=log,
                stderr=subprocess.STDOUT,timeout=20.)
        report['save_map']={'result':0 if saved.returncode==0 else 255,'exit_code':saved.returncode}
        for name,kind,filename in [('serialize_map',SerializePoseGraph,'pose_graph')]:
            client=node.create_client(kind,'/slam_toolbox/'+name)
            if not client.wait_for_service(timeout_sec=10.):raise RuntimeError('Missing '+name)
            request=kind.Request()
            request.filename=str(output/filename)
            future=client.call_async(request)
            rclpy.spin_until_future_complete(node,future,timeout_sec=20.)
            if not future.done():raise RuntimeError('Timed out during '+name)
            response=future.result();report[name]={'result':int(response.result)}
        report['files']=[{'name':p.name,'bytes':p.stat().st_size}
                         for p in output.iterdir() if p.is_file() and p.name!='save_report.json']
        (output/'save_report.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
        if any(report[name]['result']!=0 for name in ('save_map','serialize_map')):raise SystemExit(1)
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
