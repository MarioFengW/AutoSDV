#!/usr/bin/env python3
"""Set the route for one final-project segment on the running stack (car or simulator).

    python3 final/goal.py SEGMENT [--init]

SEGMENT: 1 parking, 2 uturn, 3 obstacle, 4 speed, full (1-4), home (back to the start).
--init also sets the initial pose to the segment's start (the car must stand there,
roughly; NDT refines it). Without it the route starts from wherever the car is localized.

It never engages: press Auto yourself (RViz / web UI) once the route is shown.
Run from the repo root with scripts/env.sh sourced, while lab3/run.sh is up.
"""
import argparse
import math
import sys

from autosdv_lab3.route import AdApi, Leg

W, S, N, E = math.pi, -math.pi / 2, math.pi / 2, 0.0
#            start pose (x, y, yaw)    goal pose (x, y, yaw)
SEGMENTS = {
    '1':    ((15.0, -0.3, W),     (-1.5, -0.3, W)),      # parking stop line at x 8.3, in the recess
    '2':    ((-4.85, -3.0, S),    (-4.85, -3.0, N)),     # spur, same place both ways
    '3':    ((-4.85, -1.0, N),    (-5.95, 22.0, N)),     # box at y 11.5-13.5
    '4':    ((-3.0, 25.6, E),     (17.8, 25.6, E)),      # bump x ~4.2
    'full': ((15.0, -0.3, W),     (17.8, 25.6, E)),
    'home': ((17.8, 25.6, E),     (15.0, -0.3, W)),
}
ALIASES = {'parking': '1', 'uturn': '2', 'obstacle': '3', 'speed': '4'}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('segment', choices=sorted(SEGMENTS) + sorted(ALIASES))
    ap.add_argument('--init', action='store_true', help="set the initial pose to the segment's start")
    a = ap.parse_args()
    start, goal = SEGMENTS[ALIASES.get(a.segment, a.segment)]

    import rclpy
    from rclpy.node import Node
    rclpy.init()
    api = AdApi(Node('final_goal'))
    if a.init:
        ok, msg = api.initialize(start)
        print(f'initial pose ({start[0]}, {start[1]}): {"ok" if ok else msg}')
        if not ok:
            return 1
        # the pose moves only once localization has taken it (NDT refines it on the car)
        near = lambda: (q := api.pose()) is not None and math.hypot(q[0] - start[0], q[1] - start[1]) < 1.0  # noqa: E731
        if not api.wait_for(near, 20.0):
            print('  the localized pose did not come within 1 m of the start in 20 s: '
                  'check NDT in RViz before setting a route')
            return 4
    p = api.wait_for(lambda: api.pose() is not None, 10.0) and api.pose()
    if not p:
        print('no localized pose: is lab3/run.sh up, and the car localized?')
        return 2
    d = math.hypot(p[0] - start[0], p[1] - start[1])
    print(f'car at ({p[0]:.2f}, {p[1]:.2f}), yaw {math.degrees(p[2]):.0f} deg; '
          f'{d:.2f} m from the segment start')
    if d > 1.5:
        print('  WARNING: more than 1.5 m from the start; check the pose in RViz')
    ok, msg = api.set_route(Leg(goal, [], 0.0, []))
    print(f'route to ({goal[0]}, {goal[1]}): {"set" if ok else "REFUSED: " + msg}')
    print('Not engaged: press Auto when the route looks right.' if ok else '')
    return 0 if ok else 3


if __name__ == '__main__':
    sys.exit(main())
