#!/usr/bin/env python3
"""Start an isolated mapping smoke test and save sensor-derived map evidence."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from collections import deque

import numpy as np
import yaml
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener, TransformException
from baja_perception_sim.gazebo_runner import stop_group
from baja_perception_sim.geometry import track_samples, track_length, lap_distance
from baja_demo_slam.evaluation import initial_alignment
from scipy.spatial import cKDTree
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim-seconds', type=float, default=8.)
    parser.add_argument('--wall-timeout', type=float, default=180.)
    parser.add_argument('--speed', type=float, default=1.)
    parser.add_argument('--seed', type=int, default=42, help='Random scene seed, passed to the simulator')
    parser.add_argument('--require-lap', action='store_true')
    parser.add_argument('--level-ground', action='store_true')
    parser.add_argument('--compare-level-ground', action='store_true', help='Run candidate on identical sensor inputs')
    parser.add_argument('--compare-amcl', action='store_true', help='Compare saved-map AMCL with slam_toolbox on the same sensors')
    parser.add_argument('--localizer', choices=['slam_toolbox','amcl'], default='slam_toolbox')
    parser.add_argument('--localize-map', type=Path, help='Saved pose graph prefix, without suffix')
    parser.add_argument('--reference-trajectory', type=Path, help='Training run estimated_trajectory.npz for fixed map-to-truth gauge')
    parser.add_argument('--initial-pose', type=float, nargs=3, default=[.5, -.5, .1], metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--max-localization-rmse', type=float, default=.5, help='Experimental last-5s position RMSE check in metres; not an assignment threshold')
    parser.add_argument('--save-state', action='store_true', help='Save map and pose graph before stopping the single mapping session')
    parser.add_argument('--output', type=Path, default=Path('generated/slam_smoke'))
    args = parser.parse_args()
    compare_candidate = args.compare_level_ground or args.compare_amcl
    if args.compare_amcl and (not args.localize_map or args.compare_level_ground or args.localizer!='slam_toolbox'):
        parser.error('--compare-amcl requires saved-map localization with slam_toolbox as baseline')
    if args.localizer=='amcl' and not args.localize_map:
        parser.error('AMCL requires --localize-map')
    if args.compare_level_ground and args.level_ground:
        parser.error('Comparison baseline must keep --level-ground disabled')
    if args.localize_map and (args.compare_level_ground or not args.reference_trajectory):
        parser.error('Localization requires --reference-trajectory and excludes --compare-level-ground')
    if args.save_state and (args.localize_map or args.compare_level_ground):
        parser.error('--save-state requires a single mapping node')
    reference = None
    graph_hashes = {}
    occupancy_hashes = {}
    if args.localize_map:
        args.localize_map = args.localize_map.resolve()
        for suffix in ('.posegraph', '.data'):
            path = Path(str(args.localize_map)+suffix)
            if not path.is_file(): parser.error('Missing saved graph: '+str(path))
            graph_hashes[suffix] = hashlib.sha256(path.read_bytes()).hexdigest()
        training = np.load(args.reference_trajectory)['pairs']
        reference = (training[0, 4:7], training[0, 1:4])
        if args.compare_amcl or args.localizer=='amcl':
            map_yaml=args.localize_map.parent/'occupancy.yaml'
            if not map_yaml.is_file():parser.error('AMCL requires '+str(map_yaml))
            image_path=map_yaml.parent/yaml.safe_load(map_yaml.read_text())['image']
            for path in (map_yaml,image_path):
                occupancy_hashes[str(path.resolve())]=hashlib.sha256(path.read_bytes()).hexdigest()
    root = Path(__file__).resolve().parents[1]
    output = args.output.resolve(); output.mkdir(parents=True, exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='82', GZ_PARTITION='baja_slam_validation',
        FASTRTPS_DEFAULT_PROFILES_FILE=str(root/'src/baja_perception_sim/config/fastdds_large_data.xml'))
    processes, logs = [], []
    rclpy.init(); node = Node('slam_validation')
    buffer = Buffer(); listener = TransformListener(buffer, node)
    counts = dict(scan=0, wheel_odom=0, map=0, transform=0)
    latest = {}; known = []; truth_queue = deque(maxlen=250); matched = []
    processed_pose_times = []
    candidate_pose_times = []
    scan_samples = {'baseline':{}, 'candidate':{}}

    def compare_scan(msg, side):
        stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        scan_samples[side][stamp] = np.asarray(msg.ranges, dtype=np.float32)
        other = 'candidate' if side=='baseline' else 'baseline'
        if stamp in scan_samples[other]:
            equal = np.array_equal(scan_samples[side].pop(stamp),scan_samples[other].pop(stamp),equal_nan=True)
            counts['same_scan_pairs'] = counts.get('same_scan_pairs',0)+1
            counts['scan_mismatches'] = counts.get('scan_mismatches',0)+int(not equal)

    def scan(msg):
        counts['scan'] += 1
        latest['scan_finite'] = int(np.isfinite(msg.ranges).sum())
        latest['scan_frame'] = msg.header.frame_id
        if args.compare_amcl:compare_scan(msg,'baseline')

    def odom(msg):
        counts['wheel_odom'] += 1
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        latest['sim_seconds'] = stamp
        try:
            t = buffer.lookup_transform('slam_map', 'slam_base_link', Time()).transform
            latest['estimated_position'] = [t.translation.x, t.translation.y]
            counts['transform'] += 1
        except TransformException:
            pass

    def map_msg(msg):
        counts['map'] += 1; latest['map'] = msg
        known.append(int((np.asarray(msg.data) >= 0).sum()))

    def truth(msg):
        # Independent evaluator only. Neither adapter nor mapper gets this.
        truth_queue.append(msg)

    def localized_pose(msg):
        counts['processed_pose'] = counts.get('processed_pose', 0)+1
        latest['processed_pose_time'] = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        processed_pose_times.append(latest['processed_pose_time'])

    def candidate_pose(msg):
        candidate_pose_times.append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
        counts['candidate_processed_pose']=len(candidate_pose_times)

    def yaw(q):
        return np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def match():
        while truth_queue:
            m = truth_queue[0]
            try:
                t = buffer.lookup_transform('slam_map', 'slam_base_link', Time.from_msg(m.header.stamp)).transform
                w = buffer.lookup_transform('wheel_odom', 'slam_base_link', Time.from_msg(m.header.stamp)).transform
                if compare_candidate:
                    c = buffer.lookup_transform('candidate_slam_map', 'candidate_slam_base_link', Time.from_msg(m.header.stamp)).transform
            except TransformException:
                break
            p, q = m.pose.pose.position, m.pose.pose.orientation
            stamp = m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            matched.append([stamp,p.x,p.y,yaw(q),t.translation.x,t.translation.y,yaw(t.rotation),
                            w.translation.x,w.translation.y,yaw(w.rotation)])
            if compare_candidate:matched[-1]+=[c.translation.x,c.translation.y,yaw(c.rotation)]
            truth_queue.popleft()

    node.create_subscription(LaserScan, '/slam/scan', scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/slam/odom', odom, 10)
    node.create_subscription(Odometry, '/ground_truth/odom', truth, 10)
    if args.localize_map:
        node.create_subscription(PoseWithCovarianceStamped,
            '/slam/amcl_pose' if args.localizer=='amcl' else '/pose', localized_pose, 10)
    if args.compare_amcl:
        node.create_subscription(PoseWithCovarianceStamped,'/candidate_slam/amcl_pose',candidate_pose,10)
        node.create_subscription(LaserScan,'/candidate_slam/scan',lambda m:compare_scan(m,'candidate'),qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, '/slam/map', map_msg,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if compare_candidate:
        node.create_subscription(OccupancyGrid,'/candidate_slam/map',
            lambda m:latest.update(candidate_map=m),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        commands=[
            ('mapping', ['ros2', 'launch', 'baja_demo_slam', 'mapping.launch.py', 'rviz:=false',
                         'level_ground:='+str(args.level_ground).lower()]),
            ('simulation', ['./run.sh', '--headless', '--speed',str(args.speed), '--seed', str(args.seed), '--algorithm', 'baja_demo_perception', '--run-dir', str(output)])]
        if args.localize_map:
            commands[0][1].extend(['localization:=true', 'localizer:='+args.localizer, 'map_file:='+str(args.localize_map)]+
                ['initial_'+axis+':='+str(value) for axis,value in zip(('x','y','yaw'),args.initial_pose)])
        if args.compare_level_ground:
            # ROS parameter files are keyed by node name. Preserve every
            # baseline setting under the candidate's distinct node name.
            defaults=Path(get_package_share_directory('slam_toolbox'))/'config/mapper_params_online_async.yaml'
            candidate_config=output/'candidate_params.yaml'
            candidate_config.write_text(yaml.safe_dump({'candidate_slam_toolbox':
                yaml.safe_load(defaults.read_text())['slam_toolbox']}))
            commands += [('candidate_inputs', [str(Path(get_package_prefix('baja_demo_slam'))/'lib/baja_demo_slam/inputs'),
                '--ros-args','-r','__node:=candidate_inputs','-p','use_sim_time:=true',
                '-p','level_ground:=true','-p','frame_prefix:=candidate_','-p','output_prefix:=/candidate_slam']),
                ('candidate_mapper',[str(Path(get_package_prefix('slam_toolbox'))/'lib/slam_toolbox/async_slam_toolbox_node'),
                '--ros-args','-r','__node:=candidate_slam_toolbox','--params-file',
                str(candidate_config),
                '-p','use_sim_time:=true','-p','map_frame:=candidate_slam_map','-p','odom_frame:=candidate_wheel_odom',
                '-p','base_frame:=candidate_slam_base_link','-p','scan_topic:=/candidate_slam/scan',
                '-p','resolution:=0.1','-p','map_update_interval:=1.0','-p','max_laser_range:=30.0',
                '-p','min_laser_range:=2.0','-p','minimum_travel_distance:=0.3','-p','minimum_time_interval:=0.1',
                '-r','map:=/candidate_slam/map','-r','map_metadata:=/candidate_slam/map_metadata'])]
        if args.compare_amcl:
            commands += [('candidate_amcl',['ros2','launch','baja_demo_slam','mapping.launch.py',
                'rviz:=false','localization:=true','localizer:=amcl','start_bridge:=false',
                'frame_prefix:=candidate_','output_prefix:=/candidate_slam',
                'level_ground:='+str(args.level_ground).lower(),'map_file:='+str(args.localize_map)]+
                ['initial_'+axis+':='+str(value) for axis,value in zip(('x','y','yaw'),args.initial_pose)])]
        for name,command in commands:
            log = (output/(name+'.log')).open('w'); logs.append(log)
            processes.append(subprocess.Popen(command, cwd=root, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True))
        started = last_print = time.monotonic()
        while time.monotonic()-started < args.wall_timeout:
            rclpy.spin_once(node, timeout_sec=.1)
            match()
            if any(p.poll() is not None for p in processes): break
            if time.monotonic()-last_print > 15:
                print(json.dumps({'counts':counts, 'sim_seconds':latest.get('sim_seconds'),
                                  'known_cells':known[-1] if known else 0}), flush=True)
                last_print = time.monotonic()
            required_maps=1 if args.localizer=='amcl' else 2
            if latest.get('sim_seconds', 0) >= args.sim_seconds and counts['map'] >= required_maps: break
        report = {'seed':args.seed, 'speed_mps':args.speed,
                  'requested_sim_seconds':args.sim_seconds,
                  'level_ground':args.level_ground, 'compare_level_ground':args.compare_level_ground,
                  'localizer':args.localizer, 'compare_amcl':args.compare_amcl,
                  'counts':counts, 'sim_seconds':latest.get('sim_seconds', 0),
                  'known_cells':known, 'estimated_position':latest.get('estimated_position'),
                  'scan_finite':latest.get('scan_finite', 0),
                  'scope':'Short sensor-only mapping test; no closure/accuracy claim'}
        if matched:
            pairs=np.asarray(matched)
            aligned,error,heading=initial_alignment(pairs[:,4:7],pairs[:,1:4],reference=reference)
            report['position_evaluation']={'matched_poses':len(pairs),
                'alignment':'Training first pose SE(2), fixed before this run' if reference is not None else 'First pose SE(2) only; exact timestamp TF; no trajectory fit',
                'rmse_m':float(np.sqrt(np.mean(error**2))), 'max_m':float(max(error)),
                'final_m':float(error[-1]), 'yaw_rmse_deg':float(np.degrees(np.sqrt(np.mean(heading**2))))}
            wheel_aligned,wheel_error,wheel_heading=initial_alignment(pairs[:,7:10],pairs[:,1:4])
            report['wheel_evaluation']={'matched_poses':len(pairs),
                'rmse_m':float(np.sqrt(np.mean(wheel_error**2))), 'max_m':float(max(wheel_error)),
                'final_m':float(wheel_error[-1]),
                'yaw_rmse_deg':float(np.degrees(np.sqrt(np.mean(wheel_heading**2))))}
            scene=json.loads((output/'scene/scene.json').read_text())
            track_reference=track_samples(scene['config']['track'])[:,:2]
            length=track_length(scene['config']['track'])
            progress=lap_distance(cKDTree(track_reference).query(pairs[:,1:3])[1],len(track_reference),length)
            report['lap']={'reference_length_m':length,'forward_progress_m':progress,'completed':progress>=length}
            np.savez_compressed(output/'estimated_trajectory.npz',pairs=pairs,aligned=aligned,error=error,
                                wheel_aligned=wheel_aligned,wheel_error=wheel_error)
            if compare_candidate:
                candidate_aligned,candidate_error,candidate_heading=initial_alignment(pairs[:,10:13],pairs[:,1:4],reference=reference)
                report['candidate_evaluation']={'matched_poses':len(pairs),'same_sensor_run':True,
                    'backend':'amcl' if args.compare_amcl else 'ground_level_slam_toolbox',
                    'alignment':'Training first pose SE(2), fixed before this run' if reference is not None else 'First pose SE(2) only',
                    'rmse_m':float(np.sqrt(np.mean(candidate_error**2))),'max_m':float(max(candidate_error)),
                    'final_m':float(candidate_error[-1]),
                    'yaw_rmse_deg':float(np.degrees(np.sqrt(np.mean(candidate_heading**2))))}
                np.savez_compressed(output/'candidate_trajectory.npz',pairs=pairs,aligned=candidate_aligned,error=candidate_error)
        if 'map' in latest:
            m = latest['map']; grid = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
            np.savez_compressed(output/'map.npz', data=grid, resolution=m.info.resolution,
                origin=[m.info.origin.position.x, m.info.origin.position.y])
            pixels = np.where(grid < 0, 205, 254*(1-grid.astype(float)/100)).astype(np.uint8)
            Image.fromarray(np.flipud(pixels)).save(output/'map.png')
            report['map'] = {'frame':m.header.frame_id, 'width':m.info.width, 'height':m.info.height,
                'resolution':m.info.resolution, 'occupied_cells':int((grid>=65).sum()),
                'free_cells':int((grid==0).sum()), 'unknown_cells':int((grid<0).sum())}
        if 'candidate_map' in latest:
            m=latest['candidate_map'];grid=np.asarray(m.data,dtype=np.int8).reshape(m.info.height,m.info.width)
            np.savez_compressed(output/'candidate_map.npz',data=grid,resolution=m.info.resolution,
                origin=[m.info.origin.position.x,m.info.origin.position.y])
            pixels=np.where(grid<0,205,254*(1-grid.astype(float)/100)).astype(np.uint8)
            Image.fromarray(np.flipud(pixels)).save(output/'candidate_map.png')
            report['candidate_map']={'frame':m.header.frame_id,'width':m.info.width,
                'height':m.info.height,'resolution':m.info.resolution,
                'occupied_cells':int((grid>=65).sum()),'free_cells':int((grid==0).sum()),
                'unknown_cells':int((grid<0).sum())}
        report['checks'] = {'duration':report['sim_seconds']>=args.sim_seconds,
            'wheel_odom':counts['wheel_odom']>10, 'scan':counts['scan']>5 and report['scan_finite']>10,
            'estimated_transform':counts['transform']>0, 'map_updates':counts['map']>=(1 if args.localizer=='amcl' else 2),
            'map_grows':len(known)>=2 and max(known)>known[0],
            'occupied':report.get('map',{}).get('occupied_cells',0)>10,
            'free':report.get('map',{}).get('free_cells',0)>10}
        if args.require_lap:
            report['checks']['completed_lap']=report.get('lap',{}).get('completed',False)
            report['checks']['matched_pose_coverage']=len(matched)>=.8*counts['wheel_odom']
        if compare_candidate:
            report['checks']['candidate_map']=report.get('candidate_map',{}).get('occupied_cells',0)>10 and report.get('candidate_map',{}).get('free_cells',0)>10
            report['checks']['comparison_pose_coverage']=len(matched)>=.8*counts['wheel_odom']
        if args.compare_amcl:
            report['checks']['identical_scan_inputs']=counts.get('same_scan_pairs',0)>=.8*counts['scan'] and counts.get('scan_mismatches',0)==0
        if args.localize_map:
            report['checks'].pop('map_grows')
            report['checks']['matched_pose_coverage']=len(matched)>=.8*counts['wheel_odom']
            unchanged=all(hashlib.sha256(Path(str(args.localize_map)+suffix).read_bytes()).hexdigest()==digest
                          for suffix,digest in graph_hashes.items())
            report['checks']['saved_graph_unchanged']=unchanged
            if occupancy_hashes:
                report['checks']['saved_occupancy_unchanged']=all(hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest
                                                               for path,digest in occupancy_hashes.items())
            report['checks']['localization_pose_updates']=counts.get('processed_pose',0)>10 and latest.get('processed_pose_time',0)>=args.sim_seconds-1.
            gaps=np.diff([0., *sorted(set(processed_pose_times)), report['sim_seconds']])
            report['checks']['continuous_localization_updates']=len(processed_pose_times)>1 and float(max(gaps))<=1.
            report['localization']={'map_file':str(args.localize_map),
                'reference_trajectory':str(args.reference_trajectory.resolve()),
                'initial_pose':args.initial_pose, 'graph_sha256':graph_hashes,
                'occupancy_sha256':occupancy_hashes,
                'max_processed_pose_gap_s':float(max(gaps)),
                'scope':'Hinted saved-map localization, not global/kidnapped-robot recovery'}
            if matched:
                tail=pairs[:,0]>=pairs[-1,0]-5.
                report['localization']['last_5s_rmse_m']=float(np.sqrt(np.mean(error[tail]**2)))
                report['localization']['first_error_m']=float(error[0])
                report['localization']['last_processed_pose_time']=latest.get('processed_pose_time')
                report['localization']['experimental_rmse_limit_m']=args.max_localization_rmse
                report['localization']['segments']=[]
                for begin in np.arange(0.,args.sim_seconds,10.):
                    mask=(pairs[:,0]>=begin)&(pairs[:,0]<min(begin+10.,args.sim_seconds))
                    if mask.any():
                        report['localization']['segments'].append({'begin_s':float(begin),
                            'end_s':float(min(begin+10.,args.sim_seconds)), 'poses':int(mask.sum()),
                            'rmse_m':float(np.sqrt(np.mean(error[mask]**2))), 'max_m':float(max(error[mask]))})
                if args.compare_amcl:
                    report['candidate_evaluation']['segments']=[]
                    for segment in report['localization']['segments']:
                        mask=(pairs[:,0]>=segment['begin_s'])&(pairs[:,0]<segment['end_s'])
                        report['candidate_evaluation']['segments'].append({'begin_s':segment['begin_s'],
                            'end_s':segment['end_s'],'rmse_m':float(np.sqrt(np.mean(candidate_error[mask]**2))),
                            'max_m':float(max(candidate_error[mask]))})
                np.savez_compressed(output/'localization_updates.npz',times=processed_pose_times)
                report['checks']['localization_tail_rmse']=report['localization']['last_5s_rmse_m']<=args.max_localization_rmse
                if args.compare_amcl:
                    candidate_gaps=np.diff([0.,*sorted(set(candidate_pose_times)),report['sim_seconds']])
                    report['candidate_evaluation'].update(last_5s_rmse_m=float(np.sqrt(np.mean(candidate_error[tail]**2))),
                        max_processed_pose_gap_s=float(max(candidate_gaps)))
                    report['checks']['candidate_localization_updates']=len(candidate_pose_times)>10 and candidate_pose_times[-1]>=args.sim_seconds-1.
                    report['checks']['candidate_continuous_updates']=len(candidate_pose_times)>1 and float(max(candidate_gaps))<=1.
                    report['checks']['candidate_tail_rmse']=report['candidate_evaluation']['last_5s_rmse_m']<=args.max_localization_rmse
                    np.savez_compressed(output/'candidate_localization_updates.npz',times=candidate_pose_times)
            else:
                report['checks']['localization_tail_rmse']=False
        if args.save_state:
            with (output/'save_state.log').open('w') as log:
                saved=subprocess.run(['python3',str(root/'scripts/save_slam_state.py'),
                    '--output',str(output/'saved_state'),'--min-sim-time',str(args.sim_seconds)],
                    cwd=root,stdout=log,stderr=subprocess.STDOUT,timeout=110.)
            report['checks']['saved_state']=saved.returncode==0
        report['scope']='Saved-map localization; fixed training gauge; truth only in evaluator' if args.localize_map else 'Sensor-only mapping; truth used by evaluator only; loop-closure event not asserted'
        (output/'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    finally:
        for p in processes:
            if p.poll() is None: p.send_signal(signal.SIGINT)
        for p in processes:
            try: p.wait(timeout=25)
            except subprocess.TimeoutExpired: stop_group(p)
        for log in logs: log.close()
        node.destroy_node(); rclpy.try_shutdown()
    if not all(report['checks'].values()): raise SystemExit(1)


if __name__ == '__main__': main()
