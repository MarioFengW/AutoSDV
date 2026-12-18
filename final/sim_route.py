#!/usr/bin/env python3
"""Drive the final route once in the RC simulator and log what the car did.

    python3 final/sim_route.py [--map final/map] [--start X Y YAW] [--goal X Y YAW]
                               [--speed-kmh 12] [--timeout 600] [--rviz]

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
import signal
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


SIM_DOMAIN = 61             # the simulator's own ROS domain; the car's stack is on 0
OBJECTS_TOPIC = '/perception/object_recognition/objects'
EMPTY_OBJECTS = 'autoware_dummy_perception_publisher/empty_objects_publisher'


def stop_empty_objects(stack, node, api, topic, timeout=20.0):
    """Stop the stock empty_objects_publisher of this run's own stack (the session
    main() started) and return how many publishers the topic has once it is gone."""
    pids = subprocess.run(['pgrep', '-s', str(stack.pid), '-f', EMPTY_OBJECTS],
                          capture_output=True, text=True).stdout.split()
    for pid in pids:
        os.kill(int(pid), signal.SIGTERM)
    deadline = time.monotonic() + timeout
    n = node.count_publishers(topic)
    while n > 1 and time.monotonic() < deadline:
        api.spin(0.2)
        n = node.count_publishers(topic)
    return n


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
    ap.add_argument('--speed-kmh', type=float, default=12.0)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--rviz', action='store_true')
    ap.add_argument('--obstacle', nargs='+', type=float, metavar='X Y [SIZE]',
                    help='a dummy box (default 0.3 m) placed once the route is set')
    ap.add_argument('--remove-after', type=float, metavar='S',
                    help='take the box away after the car has stood still S s near it')
    ap.add_argument('--web-addr', default='127.0.0.1:8096')
    ap.add_argument('--domain', type=int, default=SIM_DOMAIN,
                    help=f'ROS_DOMAIN_ID for the simulator (default {SIM_DOMAIN}, or $ROS_DOMAIN_ID if it is set '
                         'and not 0); never the car\'s 0')
    a = ap.parse_args()
    # the car's stack runs on domain 0: a simulator there answers the car's AD API and
    # publishes /tf and the pose beside it (2026-12-18, the car stack up: the sim's
    # initialize went unanswered and the route went to the car). Its own domain, always
    env = os.environ.get('ROS_DOMAIN_ID', '0')
    domain = int(env) if env not in ('', '0') and a.domain == SIM_DOMAIN else a.domain
    if domain == 0:
        sys.exit('sim_route: refusing ROS_DOMAIN_ID 0, the car\'s; pass --domain N')
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    print(f'ROS_DOMAIN_ID {domain}')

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
    # every stage between the avoidance module and the controller, to see which one
    # shortens a shift: behavior path (avoidance output) -> behavior velocity ->
    # path optimizer -> motion velocity planner -> final
    from autoware_internal_planning_msgs.msg import PathWithLaneId
    from autoware_planning_msgs.msg import Path
    lp = '/planning/scenario_planning/lane_driving/'
    for key, typ, topic in [
            ('1_behavior_path', PathWithLaneId, lp + 'behavior_planning/path_with_lane_id'),
            ('2_behavior_velocity', Path, lp + 'behavior_planning/path'),
            ('3_path_optimizer', Trajectory, lp + 'motion_planning/path_optimizer/trajectory'),
            ('4_path_smoother', Trajectory, lp + 'motion_planning/path_smoother/path')]:
        node.create_subscription(typ, topic, lambda m, k=key: traj.__setitem__(k, m), 1)

    def dump_traj(tag):
        for k, m in traj.items():
            if not hasattr(m, 'points'):
                continue
            with open(run / f'traj_{tag}_{k}.csv', 'w') as g:
                g.write('x,y,yaw,v\n')
                for q in m.points:
                    q = getattr(q, 'point', q)       # PathPointWithLaneId wraps a PathPoint
                    o = q.pose.orientation
                    yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
                    g.write(f'{q.pose.position.x:.3f},{q.pose.position.y:.3f},{yaw:.3f},{q.longitudinal_velocity_mps:.3f}\n')
            lb, rb = getattr(m, 'left_bound', None), getattr(m, 'right_bound', None)
            if lb:
                with open(run / f'bounds_{tag}_{k}.csv', 'w') as g:
                    g.write('side,x,y\n')
                    for side, B in (('L', lb), ('R', rb)):
                        for q in B:
                            g.write(f'{side},{q.x:.3f},{q.y:.3f}\n')
    from tier4_simulation_msgs.msg import DummyObject
    from autoware_perception_msgs.msg import ObjectClassification, Shape
    obj_pub = node.create_publisher(DummyObject, '/simulation/dummy_perception_publisher/object_info', 10)
    # rc_sim runs dummy perception with use_object_recognition false: it publishes the
    # box's points only, and the stock simulator launch puts an empty_objects_publisher on
    # /perception/object_recognition/objects in place of perception, so the planner never
    # sees the box. Stand in for perception + tracking + prediction: the box as a static,
    # perfectly known object at 10 Hz while it is there (an empty list otherwise), and stop
    # that empty publisher (stop_empty_objects below); with both on the topic the box
    # flickered 1/0 every ~50 ms, and the car crept through it or swerved round it
    from autoware_perception_msgs.msg import PredictedObject, PredictedObjects
    pred_pub = node.create_publisher(PredictedObjects, OBJECTS_TOPIC, 10)
    box = {'on': False}

    def publish_objects():
        out = PredictedObjects()
        out.header.frame_id = 'map'
        if api.odom is None:
            return
        out.header.stamp = api.odom.header.stamp      # simulated time, as the planners run on
        if box['on']:
            size = a.obstacle[2] if len(a.obstacle) > 2 else 0.3
            o = PredictedObject()
            o.object_id.uuid = list(b'final-obstacle-1')
            o.existence_probability = 1.0
            c = ObjectClassification(); c.label = ObjectClassification.UNKNOWN; c.probability = 1.0
            o.classification = [c]
            ps = o.kinematics.initial_pose_with_covariance.pose
            ps.position.x, ps.position.y = a.obstacle[0], a.obstacle[1]
            ps.position.z = api.odom.pose.pose.position.z + size / 2
            ps.orientation.w = 1.0
            o.shape.type = Shape.BOUNDING_BOX
            o.shape.dimensions.x = o.shape.dimensions.y = o.shape.dimensions.z = size
            # a stationary object still needs a predicted path (the motion velocity
            # planner otherwise logs 'Failed to calculate the predicted object pose')
            from autoware_perception_msgs.msg import PredictedPath
            path = PredictedPath(); path.confidence = 1.0
            path.time_step.sec, path.time_step.nanosec = 0, 500_000_000
            path.path = [ps] * 20
            o.kinematics.predicted_paths = [path]
            out.objects.append(o)
        pred_pub.publish(out)
    if a.obstacle:
        node.create_timer(0.1, publish_objects)

    def obstacle(action):
        m = DummyObject()
        m.header.frame_id = 'map'
        m.header.stamp = node.get_clock().now().to_msg()
        m.id.uuid = list(b'final-obstacle-1')
        ox, oy = a.obstacle[0], a.obstacle[1]
        size = a.obstacle[2] if len(a.obstacle) > 2 else 0.3
        m.initial_state.pose_covariance.pose.position.x = ox
        m.initial_state.pose_covariance.pose.position.y = oy
        m.initial_state.pose_covariance.pose.position.z = api.odom.pose.pose.position.z + size / 2
        m.initial_state.pose_covariance.pose.orientation.w = 1.0
        c = ObjectClassification(); c.label = ObjectClassification.UNKNOWN; c.probability = 1.0
        m.classification = c
        m.shape.type = Shape.BOUNDING_BOX
        m.shape.dimensions.x = m.shape.dimensions.y = m.shape.dimensions.z = size
        m.max_velocity = m.min_velocity = 0.0
        m.action = action
        obj_pub.publish(m)
    from autoware_adapi_v1_msgs.msg import SteeringFactorArray, VelocityFactorArray
    factors = {}

    def on_factors(kind, m):
        for f in m.factors:
            key = (kind, f.behavior, f.status)
            if key not in factors:
                factors[key] = True
                p = api.pose()
                where = f' car at ({p[0]:.1f}, {p[1]:.1f})' if p else ''
                say(f'{kind}: {f.behavior} status {f.status}{where} {getattr(f, "detail", "")}')
    from visualization_msgs.msg import MarkerArray
    seen_txt = set()

    def on_markers(m):
        for k in m.markers:
            if k.text and (k.ns, k.text) not in seen_txt and len(seen_txt) < 60:
                seen_txt.add((k.ns, k.text))
                say(f'avoidance debug [{k.ns}] {k.text!r} at ({k.pose.position.x:.1f}, {k.pose.position.y:.1f})')
    node.create_subscription(MarkerArray, '/planning/scenario_planning/lane_driving/behavior_planning/'
                             'behavior_path_planner/debug/static_obstacle_avoidance', on_markers, 10)
    node.create_subscription(VelocityFactorArray, '/api/planning/velocity_factors',
                             lambda m: on_factors('velocity', m), 10)
    node.create_subscription(SteeringFactorArray, '/api/planning/steering_factors',
                             lambda m: on_factors('steering', m), 10)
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
    if a.obstacle:
        n = stop_empty_objects(stack, node, api, OBJECTS_TOPIC)
        if n != 1:
            say(f'{OBJECTS_TOPIC} has {n} publishers, not only this one: the box would flicker')
            return 8
        say(f'empty_objects_publisher stopped; {OBJECTS_TOPIC} is published here only')
        for _ in range(3):
            obstacle(DummyObject.ADD); api.spin(0.3)
        box['on'] = True
        say(f'obstacle {a.obstacle} placed')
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
    closest, removed = None, False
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
        if a.obstacle:
            d = math.hypot(p[0] - a.obstacle[0], p[1] - a.obstacle[1])
            for mark in (5.0, 3.0, 1.5):
                if d < mark and f'dump{mark}' not in traj:
                    traj[f'dump{mark}'] = True
                    dump_traj(f'at{mark:g}m')
            if closest is None or d < closest[0]:
                closest = (d, p[0], p[1])
            if (a.remove_after and not removed and stops and stops[-1][1] is None
                    and d < 6.0 and t - t_sim0 - stops[-1][0] > a.remove_after):
                obstacle(DummyObject.DELETE); box['on'] = False; removed = True
                say(f'obstacle removed after {a.remove_after:g} s stopped, {d:.2f} m from it')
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
            if closest:
                say(f'closest to the obstacle centre: {closest[0]:.2f} m')
            say(f'STUCK 30 s at ({p[0]:.2f}, {p[1]:.2f})'); dump_traj('stuck'); f.close(); return 5
        if died():
            say('the stack died'); f.close(); return 6
        if time.monotonic() > deadline:
            say('TIMEOUT'); f.close(); return 7
    if closest:
        say(f'closest to the obstacle centre: {closest[0]:.2f} m at ({closest[1]:.2f}, {closest[2]:.2f})')
    p = api.pose()
    say(f'ARRIVED at ({p[0]:.2f}, {p[1]:.2f}), {math.hypot(p[0] - a.goal[0], p[1] - a.goal[1]):.2f} m from the goal')
    f.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
