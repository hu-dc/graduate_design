#!/usr/bin/env python3
"""Capture an isolated Gazebo run in sensor time and save the scripted route."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parents[1]
MATRIX = ROOT.parent / 'results/week03_simulation/onnx_matrix_20261210'
GAZEBO = (Path.home()/'go2_gazebo')
START = GAZEBO / 'src/go2_gazebo/scripts/start_sim.sh'
SHARE = GAZEBO / 'install/go2_gazebo/share/go2_gazebo'
POLICY = SHARE / 'policies/go2_velocity/exported/policy.onnx'
DEPLOY = POLICY.parents[1] / 'params/deploy.yaml'
PLUGIN = ROOT.parent/'week21/build/libgo2_l1.so'
TOPICS = [
    '/clock', '/sim/cmd_vel', '/utlidar/cloud', '/go2_fastlio2/cloud_self_filtered',
    '/sim/body_imu', '/utlidar/imu',  '/sim/joint_states',
    '/sim/ground_truth/odom', '/tf_static',
] + [f'/sim/foot_force/{leg}' for leg in ('FR', 'FL', 'RR', 'RL')]


def stop(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('name')
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--trial', default='')
    p.add_argument('--duration', type=float)
    p.add_argument('--lidar',type=int)
    args = p.parse_args()
    import fcntl
    while True:
        cpus=None
        for ix in range(3):
            slot=open(ROOT/'logs'/('slot'+str(ix)),'a')
            try:fcntl.flock(slot,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:slot.close();continue
            cpus=set(range(4*ix,4*ix+4));break
        if cpus:break
        time.sleep(.35)
    os.sched_setaffinity(0,cpus)
    print('simulation CPU group',cpus,flush=True)
    spec = json.loads((ROOT/'configs/routes.json').read_text())[args.name]
    route = spec['targets']
    speed = spec.get('speed', .26)
    duration = args.duration or spec['duration']
    folder = ROOT / 'runs' / (args.name + args.trial)
    folder.mkdir(exist_ok=False)
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain),
                      GO2_SIM_DOMAIN_ID=str(args.domain), RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      GAZEBO_MASTER_URI=f'http://127.0.0.1:{11400 + args.domain}',
                      GAZEBO_MODEL_DATABASE_URI='', ROS_LOG_DIR=str(folder / 'ros_logs'))
    world = GAZEBO/'src/go2_gazebo/worlds/week03'/spec['world']/spec['scene']
    if not world.exists():
        world = MATRIX/'scenes'/world.name
    assert world.is_file()
    # Wall-clock pacing only. Physics timestep, solver and noise are unchanged.
    if args.trial=='_slow' or args.trial in ('_r2','_q4'):
        rate=1900
        pacing=world.parent/('scene_paced_%d.world'%rate)
        x=world.read_text().replace('<real_time_update_rate>0</real_time_update_rate>',f'<real_time_update_rate>{rate}</real_time_update_rate>')
        if not pacing.exists():pacing.write_text(x)
        assert pacing.read_text()==x
        world=pacing
    sync=(ROOT/'build/libsyncimu.so').is_file() and (os.getenv('USE_SYNC') or (ROOT/'configs/sync').exists())
    saved_world=world
    seeds=dict(physics=args.seed,lidar=args.lidar or args.seed+10000,imu=args.seed+20000,rgb=args.seed+30000)
    os.environ.update(W21_RUN=str(folder),W21_IMU_SEED=str(seeds['imu']),W21_LIDAR_SEED=str(seeds['lidar']))
    config = {**vars(args), 'pace_imu':bool(sync),'poll_hz_override':os.environ.get('W21D_POLL'), 'seeds':seeds, 'world_sha':hashlib.sha256(world.read_bytes()).hexdigest(), **spec, 'duration':duration, 'speed':speed, 'world_file': str(world),
              'lidar_plugin_sha256': hashlib.sha256(PLUGIN.read_bytes()).hexdigest(),
              'policy': str(POLICY.resolve()), 'deploy': str(DEPLOY.resolve()), 'topics': TOPICS}
    selection = ROOT/'configs/selection.json'
    if selection.is_file():
        config['candidate_selection_sha256'] = hashlib.sha256(selection.read_bytes()).hexdigest()
    (folder / 'run.json').write_text(json.dumps(config, indent=2) + '\n')
    rclpy.init()
    node = rclpy.create_node('week21_capture')
    pub = node.create_publisher(Twist, '/sim/cmd_vel', 10)
    truth = None
    stamps = []
    target_index = 0
    visited = set()
    reason = 'process exited'
    turn=spec['turn'];pause=0;turning=False;watch=None;clearance=0.;relative=0.
    def support(x,y,z,q):
        for a,b,c,h,j,w,r in spec['profile']:
            if min(a,b)-1e-5<=x<=max(a,b)+1e-5 and abs(c-y)<=w/2+.001:
                g=(j-h)/(b-a);roll=math.tan(r)*math.sqrt(1+g*g)
                nz=1/math.sqrt(1+g*g+roll*roll)
                cosrel=nz*(-g*2*(q.x*q.z+q.w*q.y)-roll*2*(q.y*q.z-q.w*q.x)+1-2*(q.x*q.x+q.y*q.y))
                return nz*(z-h-g*(x-a)-roll*(y-c)),math.acos(min(1.,max(-1.,cosrel)))
        return -1,math.pi

    def update(msg):
        nonlocal truth,clearance,relative
        h = msg.header.stamp
        pose = msg.pose.pose
        q = pose.orientation
        truth = (h.sec + h.nanosec / 1e9, pose.position.x, pose.position.y, pose.position.z,
                 math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)),
                 math.acos(max(-1., min(1., 1 - 2 * (q.x*q.x + q.y*q.y)))))
        clearance,relative=support(*truth[1:4],q)
        stamps.append(truth[0])

    node.create_subscription(Odometry, '/sim/ground_truth/odom', update, qos_profile_sensor_data)
    program = ['bash', str(START), 'ros2']
    with ExitStack() as cleanup:
        def start(label, cmd):
            log = cleanup.enter_context((folder / f'{label}.log').open('w'))
            process = subprocess.Popen(program + cmd, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            cleanup.callback(stop, process)
            return process

        sim = start('gazebo', ['launch', str(ROOT/('scripts/sync.launch.py' if sync else 'scripts/fast.launch.py' if os.environ.get('W21D_POLL') else 'scripts/sim.launch.py')),
                    'controller:=onnx', 'drive:=true', 'slam:=true', 'gui:=false', 'rviz:=false',
                    f'seed:={args.seed}', 'camera_rate:=15', f'spawn_z:={spec.get("spawn_z",.323)}',
                    f'world:={saved_world}',
                    f'policy:={POLICY}', f'policy_config:={DEPLOY}',
                    f'spawn_yaw:={spec.get("yaw", 0.)}',
                    f'spawn_x:={spec["start"][0]}', f'spawn_y:={spec["start"][1]}'])
        bag = start('record', ['bag', 'record', '-s', 'sqlite3', '--use-sim-time',
                              '--qos-profile-overrides-path', str(ROOT/'configs/bag_qos_override.yaml'),
                              '-o', str(folder / 'raw'), *TOPICS])
        began = last_print = last_send = None
        wall_start = time.monotonic()
        with (folder / 'driver.csv').open('w', buffering=1) as path:
            path.write('t,x,y,z,yaw,tilt,vx_cmd,wz_cmd,target,clearance,relative\n')
            while sim.poll() is None and bag.poll() is None:
                rclpy.spin_once(node, timeout_sec=.02)
                wall = time.monotonic()
                if truth is None:
                    if wall - wall_start > 45:
                        reason = 'truth discovery timeout'
                        break
                    continue
                t, x, y, z, yaw, tilt = truth
                if began is None:
                    began = t + 15
                    progress_wall = wall
                    progress_sim = t
                elapsed = t - began
                if t > progress_sim:
                    progress_wall = wall
                    progress_sim = t
                if wall - progress_wall > 20:
                    reason = 'simulation time stalled'
                    break
                if elapsed >= duration:
                    reason = 'duration reached'
                    break
                if relative > 1.0 or (elapsed > 3 and clearance < .16):
                    reason = 'fall threshold reached'
                    break

                if last_send is not None and (t - last_send[0] < .025 and wall - last_send[1] < .1):
                    continue
                last_send = t, wall
                cmd = Twist()
                if elapsed>=8 and elapsed<duration-2:
                    if args.name=='cal':
                        if elapsed<10.3:cmd.linear.x=.26
                        elif elapsed>=11:cmd.angular.z=.55
                    elif target_index<len(route):
                        tx,ty=route[target_index]
                        dist=math.hypot(tx-x,ty-y)
                        if dist<=.35:
                            target_index+=1
                            pause=t+(5.65 if target_index in spec['stops'] else 0)
                            turning=target_index==turn or target_index in spec['stops']
                            visited.add(str(target_index))
                        elif not target_index or t>=pause:
                            ox,oy=route[target_index-1] if target_index else spec['start']
                            dx,dy=tx-ox,ty-oy
                            length=math.hypot(dx,dy)
                            frac=min(1.,max(0.,((x-ox)*dx+(y-oy)*dy)/length**2+1.15/length))
                            a=math.atan2(oy+dy*frac-y,ox+dx*frac-x)-yaw
                            e=math.atan2(math.sin(a),math.cos(a))
                            if not target_index or abs(e)<=.08:turning=False
                            if turning:cmd.angular.z=.55*(spec['turnsign'] if abs(e)>2.8 or (target_index==turn and abs(e)>1.8) else (1 if e>0 else -1))
                            else:
                                cmd.angular.z=max(-.55,min(.55,1.5*e))
                                if abs(e)<.33:cmd.linear.x=float(speed)
                if args.name=="friction" and cmd.linear.x:cmd.linear.x=.18 if x<2 else (.36 if x<4 else .26)
                if target_index==len(route) and t>=pause+8.4:
                    reason='complete'
                    break
                if cmd.linear.x>0:
                    if watch is None or watch[2]!=target_index:watch=(t,dist,target_index,dist)
                    watch=(*watch[:3],min(watch[3],dist))
                    if dist-watch[3]>.50:reason='slip';break
                    if t-watch[0]>=5:
                        if watch[1]-dist<.10:reason='stalled';break
                        watch=(t,dist,target_index,watch[3])
                else:watch=None
                pub.publish(cmd)
                path.write(','.join(map(str, [*truth, cmd.linear.x, cmd.angular.z,target_index,clearance,relative])) + '\n')
                if last_print is None or elapsed - last_print >= 30:
                    last_print = elapsed
                    print(f'{args.name} t={elapsed:.1f} ({x:.2f}, {y:.2f}, {z:.2f}) '
                          f'tilt={math.degrees(tilt):.2f}', flush=True)
            pub.publish(Twist())
        out = dict(reason=reason, sim_duration=(truth[0] - began) if began is not None else None,
                   wall_duration=time.monotonic() - wall_start, last_truth=truth, truth_count=len(stamps),
                   visited=sorted(visited), target_count=target_index)
    (folder / 'completion.json').write_text(json.dumps(out, indent=2) + '\n')
    node.destroy_node()
    rclpy.shutdown()
    print(out, flush=True)
    if reason != 'complete':
        raise SystemExit(1)


if __name__ == '__main__':
    main()
