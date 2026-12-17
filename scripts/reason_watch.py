#!/usr/bin/env python3
"""Print why the car is slowed or stopped during a demo (Kim Jaewon 12/17).

Run next to a demo (same ROS domain as demo.py: ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1).
One line each time the winning speed request (lowest of zone / risk) changes source or reason,
with the ego route s and speed, plus every driving-mode change. Ctrl+C to stop.
"""
import re

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from pp_msgs.msg import DrivingMode, EgoState, SpeedRequest


def short(reason):
    # numbers in reasons (d=12.3) change every tick: drop them for the change test
    return re.sub(r'[-+]?\d+(\.\d+)?', '#', reason)[:90]


def main():
    rclpy.init()
    node = rclpy.create_node('reason_watch')
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
    ego, reqs, state = {}, {}, {'last': None, 'mode': None}

    def on_ego(m):
        ego[m.tick] = (m.route_s, m.speed)
        for t in [t for t in ego if t < m.tick-100]:
            del ego[t]

    def on_req(m):
        reqs.setdefault(m.tick, {})[m.source] = (m.speed, m.reason)
        cur = reqs[m.tick]
        if 'zone' not in cur or 'risk' not in cur:
            return
        src = min(cur, key=lambda k: cur[k][0])
        v, why = cur[src]
        key = (src, short(why), v < 0.05)
        s, ve = ego.get(m.tick, (float('nan'), float('nan')))
        if key != state['last']:
            state['last'] = key
            print(f'tick {m.tick:5d} s={s:6.1f} v={ve:4.2f} | {src:4s} {v:5.2f} m/s | {why[:150]}', flush=True)
        for t in [t for t in reqs if t < m.tick-20]:
            del reqs[t]

    def on_mode(m):
        if (m.mode, m.reason) != state['mode']:
            state['mode'] = (m.mode, m.reason)
            print(f'  mode {m.mode} {m.reason}', flush=True)

    node.create_subscription(EgoState, '/ego/state', on_ego, qos)
    node.create_subscription(SpeedRequest, '/planning/speed_requests', on_req, qos)
    node.create_subscription(DrivingMode, '/system/mode', on_mode, qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
