#!/usr/bin/env python3
"""Plot the measured speed recorded in a rosbag.

    python3 scripts/rosbag/plot_speed.py BAG [-o speed.png]

Reads /vehicle/status/velocity_status (the hall-sensor speed,
longitudinal_velocity) and plots it against time since the start of the bag.
Without -o the plot opens in a window. Source the ROS environment first
(source scripts/env.sh).
"""
import argparse

import matplotlib
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TOPIC = '/vehicle/status/velocity_status'


def read_speed(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if TOPIC not in types:
        raise SystemExit(f'{bag}: no {TOPIC} in this bag')
    msg_type = get_message(types[TOPIC])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    t, v = [], []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, msg_type)
        t.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        v.append(msg.longitudinal_velocity)
    if not t:
        raise SystemExit(f'{bag}: {TOPIC} has no messages')
    t0 = t[0]
    return [x - t0 for x in t], v


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag', help='rosbag directory')
    ap.add_argument('-o', '--out', help='write the plot to this PNG instead of showing it')
    a = ap.parse_args()

    if a.out:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    t, v = read_speed(a.bag)
    print(f'{len(v)} samples over {t[-1]:.1f} s, max {max(v):.2f} m/s')

    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, v, lw=1)
    ax.set_xlabel('time since first message [s]')
    ax.set_ylabel('measured speed [m/s]')
    ax.set_title(f'{TOPIC}\n{a.bag}', fontsize=9)
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    if a.out:
        fig.savefig(a.out, dpi=120)
        print(f'wrote {a.out}')
    else:
        plt.show()


if __name__ == '__main__':
    main()
