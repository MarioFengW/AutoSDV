#!/usr/bin/env python3
"""Drive the final route once in the RC simulator and log what the car did.

    python3 final/sim_route.py [--map final/map] [--start X Y YAW] [--goal X Y YAW]
                               [--speed-kmh 7.2] [--timeout 600] [--rviz]

Same stack as lab3_sim_lap (autosdv_rc_sim, planning_profile:=rc, the AD API), but
for a route that is not a loop: one start, one goal. Writes tmp/final_sim/<time>/
with samples.csv (t, x, y, yaw, v, mode) and stack.log, and prints a summary per
segment: time, top speed, the parking stop, where it got stuck if it did.
Run from the repo root with scripts/env.sh sourced.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml

from autosdv_lab3.route import AdApi, Leg
from autosdv_lab3.sim_lap import stop_group
from autosdv_speed_limit import speed_limit

ROOT = Path(__file__).resolve().parent.parent
SEGMENTS = [  # name, test(x, y): where each segment is on our map (checked in this order)
    ('4 speed', lambda x, y: y >= 24.0),
    ('2 U-turn', lambda x, y: y <= -1.6),
    ('3 obstacle', lambda x, y: x <= -3.0),
    ('1 parking', lambda x, y: True),
]


def seg_of(x, y):
    for name, f in SEGMENTS:
        if f(x, y):
            return name
    return '?'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='final/map')
    ap.add_argument('--start', nargs=3, type=float, default=[15.0, -0.3, math.pi])
    ap.add_argument('--goal', nargs=3, type=float, default=[17.8, 25.6, 0.0])
    ap.add_argument('--speed-kmh', type=float, default=7.2)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--rviz', action='store_true')
    ap.add_argument('--web-addr', default='127.0.0.1:8096')
    a = ap.parse_args()

    run = ROOT / 'tmp' / 'final_sim' / time.strftime('%Y%m%d_%H%M%S')
    track = run / 'map'
    track.mkdir(parents=True)
    for n in ('lanelet2_map.osm', 'pointcloud_map.pcd', 'map_projector_info.yaml'):
        os.symlink((ROOT / a.map / n).resolve(), track / n)
    pose = lambda p: {'x': p[0], 'y': p[1], 'yaw': p[2]}  # noqa: E731
    (track / 'track.yaml').write_text(yaml.safe_dump(
        {'start_pose': pose(a.start), 'goal_pose': pose(a.goal), 'length': 90.0}, sort_keys=False))
    cmd = ['play_launch', 'launch', '--web-addr', a.web_addr, '--log-dir', str(run / 'play_log'),
           'autosdv_rc_sim', 'rc_sim.launch.xml', f'rviz:={"true" if a.rviz else "false"}',
           f'track_dir:={track}', 'planning_profile:=rc']
    log = open(run / 'stack.log', 'w')
    stack = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    print(f'run dir {run}')
    try:
        return drive(a, run, stack)
    finally:
        stop_group(stack)


def drive(a, run, stack):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from autoware_internal_planning_msgs.msg import VelocityLimit
    rclpy.init()
    node = Node('final_sim_route')
    api = AdApi(node)
    pub = node.create_publisher(VelocityLimit, speed_limit.TOPIC,
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_timer(speed_limit.REPEAT_S, lambda: pub.publish(speed_limit.velocity_limit(a.speed_kmh)))
    from autoware_planning_msgs.msg import Trajectory
    traj = {}
    node.create_subscription(Trajectory, '/planning/scenario_planning/trajectory',
                             lambda m: traj.__setitem__('final', m), 1)
    node.create_subscription(Trajectory, '/planning/trajectory_generator/trajectory',
                             lambda m: traj.__setitem__('generator', m), 1)
    node.create_subscription(Trajectory, '/planning/scenario_planning/lane_driving/trajectory',
                             lambda m: traj.__setitem__('lane_driving', m), 1)

    def dump_traj(tag):
        for k, m in traj.items():
            with open(run / f'traj_{tag}_{k}.csv', 'w') as g:
                g.write('x,y,yaw,v\n')
                for q in m.points:
                    o = q.pose.orientation
                    yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
                    g.write(f'{q.pose.position.x:.3f},{q.pose.position.y:.3f},{yaw:.3f},{q.longitudinal_velocity_mps:.3f}\n')
    t0 = time.monotonic()
    say = lambda s: print(f'{time.monotonic() - t0:6.1f} s  {s}', flush=True)  # noqa: E731
    died = lambda: stack.poll() is not None  # noqa: E731
    if not api.wait_for(lambda: api.loc_state == api.LocState.INITIALIZED, 300.0, died):
        say('the simulator never came up'); return 2
    ok, msg = api.initialize(tuple(a.start))
    say(f'initial pose: {msg if not ok else "ok"}')
    api.wait_for(lambda: (p := api.pose()) is not None and math.hypot(p[0] - a.start[0], p[1] - a.start[1]) < 0.1,
                 30.0, died)
    ok, msg = api.set_route(Leg(tuple(a.goal), [], 0.0, []))
    say(f'route: {"set" if ok else "refused: " + msg}')
    if not ok:
        return 3
    if not api.wait_for(lambda: api.op is not None and api.op.is_autonomous_mode_available, 60.0, died):
        say('autonomous mode never became available'); return 4
    ok, msg = api.engage()
    say(f'engage: {msg if not ok else "autonomous"}')
    f = open(run / 'samples.csv', 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'x', 'y', 'yaw', 'v', 'auto'])
    deadline = time.monotonic() + a.timeout
    last_move, last_xy, seg, t_sim0 = None, None, None, None
    stops = []          # (t_start, t_end, x, y)
    while not api.arrived():
        api.spin(0.05)
        api.keep_engaged()
        p = api.pose()
        if p is None or api.odom is None:
            continue
        t = api.odom.header.stamp.sec + 1e-9 * api.odom.header.stamp.nanosec
        t_sim0 = t if t_sim0 is None else t_sim0
        v = api.odom.twist.twist.linear.x
        w.writerow([f'{t - t_sim0:.2f}', f'{p[0]:.3f}', f'{p[1]:.3f}', f'{p[2]:.3f}', f'{v:.3f}', int(api.autonomous())])
        s = seg_of(p[0], p[1])
        if s != seg:
            say(f'segment {s} at ({p[0]:.1f}, {p[1]:.1f})'); seg = s
        if abs(v) < 0.02:
            if not stops or stops[-1][1] is not None:
                stops.append([t - t_sim0, None, p[0], p[1]])
        elif stops and stops[-1][1] is None:
            stops[-1][1] = t - t_sim0
            if stops[-1][1] - stops[-1][0] > 0.5:
                say(f'stopped {stops[-1][1] - stops[-1][0]:.1f} s at ({stops[-1][2]:.2f}, {stops[-1][3]:.2f})')
        if last_xy is None or math.hypot(p[0] - last_xy[0], p[1] - last_xy[1]) > 0.3:
            last_xy, last_move = p, t
        if t - last_move > 30.0:
            say(f'STUCK 30 s at ({p[0]:.2f}, {p[1]:.2f})'); dump_traj('stuck'); f.close(); return 5
        if died():
            say('the stack died'); f.close(); return 6
        if time.monotonic() > deadline:
            say('TIMEOUT'); f.close(); return 7
    p = api.pose()
    say(f'ARRIVED at ({p[0]:.2f}, {p[1]:.2f}), {math.hypot(p[0] - a.goal[0], p[1] - a.goal[1]):.2f} m from the goal')
    f.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
