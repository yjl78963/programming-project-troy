"""Stationary obstacle inside the ego lane from the LiDAR (scenario 8, Kim Jaewon 12/14). No ROS.

Why this exists: the LiDAR occluder module (pp_planning lidar_occluder_core) only looks at the
two strips at the lane edges (parked cars beside the lane, scenario 2/6), and the camera
detector only knows "person". A van stopped in the middle of the ego lane was seen by nobody:
the 12/14 S8 runs drove into it at 29 km/h with and without the rule node.

This module looks at the ego corridor itself: route lateral |l - offset| <= half_width + margin (1.2 m),
0.3..2.5 m above the ego ground, from the front bumper to `horizon` m ahead. Points are binned in
0.5 m route-s cells; the nearest cell with at least `min_points` points (and a vertical extent of
at least `min_height`) is the obstacle's near face. It counts as stationary when that face stays
within `still_tol` m over `frames` consecutive LiDAR frames (route s is a map coordinate, so a
parked object keeps its s while the ego moves).

Output per frame: (s_near, stationary, points, vehicle) or None; vehicle = the near face is at
least `vehicle_width` m wide across the lane (a car or van; a pedestrian is not: no lane change
for a person, only the stop cap). Points past the route end are ignored. The last frame's points
(route s, lateral, height above the ego ground, up to 5 m) are kept for tall_in(): the school
bus check (rule_risk.py) asks whether a roadside LiDAR candidate is taller than a van. rule_risk.py uses it to request the lane
change (lane_change_start) and, until the lane is free, caps the speed so the car stops
`stop_gap` m behind it.
"""
import math

import numpy as np


def quat_to_rot(x, y, z, w):
    n = math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('INVALID_QUATERNION')
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                     (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                     (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))


class LaneObstacle:
    def __init__(self, *, half_width=1.0, margin=0.2, offset=0.0, front=2.4, horizon=50.0,
                 min_points=6, min_height=0.6, frames=4, still_tol=0.6, lidar_z=2.0,
                 vehicle_width=1.2):
        self.half, self.margin, self.offset = half_width, margin, offset
        self.front, self.horizon = front, horizon
        self.min_points, self.min_height = min_points, min_height
        self.frames, self.still_tol, self.lidar_z = frames, still_tol, lidar_z
        self.vehicle_width = vehicle_width
        self.history = []
        self.last = None             # (s, lateral, height) of the last frame, 0.3..5 m high

    def tall_in(self, s0, s1, lat_min, lat_max, h_min=2.9, h_max=4.5):
        """LiDAR returns in the last frame with route s in [s0, s1], |lateral| in
        [lat_min, lat_max] and height h_min..h_max m above the ego ground:
        (count, s spread, lateral spread). A bus (3.3-4.3 m) shows a wide rear face or a long side
        above 2.9 m; a van (2.56 m) shows none; a pole is thin in both directions."""
        if self.last is None:
            return 0, 0.0, 0.0
        s, lat, h = self.last
        m = ((s >= s0) & (s <= s1) & (np.abs(lat) >= lat_min) & (np.abs(lat) <= lat_max)
             & (h >= h_min) & (h <= h_max))
        if not m.any():
            return 0, 0.0, 0.0
        return int(m.sum()), float(np.ptp(s[m])), float(np.ptp(lat[m]))

    def reset(self):
        self.history = []

    def update(self, lidar_xyz, ego_xyz, ego_quat, ego_s, route, project):
        """lidar_xyz: Nx3 in the lidar frame (lidar_top, no rotation, lidar_z above base_link).
        ego_xyz / ego_quat: base_link pose in map. route: [(x, y), ...] in map.
        project: f(route, Nx3 map points) -> (s, lateral) (pp_planning project_points)."""
        p = np.asarray(lidar_xyz, dtype=float)
        p = p[np.isfinite(p).all(axis=1)]
        p = p + np.array((0.0, 0.0, self.lidar_z))
        body = (np.abs(p[:, 0]) <= 2.6) & (np.abs(p[:, 1]) <= 1.2)
        # coarse base_link box first (keeps the projection cheap): ahead, within ~2 lanes
        keep = ~body & (p[:, 0] > 0.0) & (p[:, 0] <= self.horizon+self.front) & (np.abs(p[:, 1]) <= 6.0)
        p = p[keep]
        found = None
        self.last = None
        if len(p):
            world = p @ quat_to_rot(*ego_quat).T + np.asarray(ego_xyz, dtype=float)
            h = world[:, 2]-ego_xyz[2]
            keep = (h >= 0.3) & (h <= 5.0)
            world, h = world[keep], h[keep]
            if len(world):
                s, lat = project(route, world)
                self.last = (s, lat, h)
                route_len = float(np.linalg.norm(np.diff(np.asarray(route, dtype=float), axis=0), axis=1).sum())
                ahead = s-(ego_s+self.front)
                sel = ((np.abs(lat-self.offset) <= self.half+self.margin) & (ahead > 0.0)
                       & (ahead <= self.horizon) & (s <= route_len) & (h <= 2.5))
                s, z, lat = s[sel], world[sel, 2], lat[sel]
                if len(s):
                    cells = np.floor(s/0.5).astype(int)
                    for c in np.unique(cells):          # sorted: nearest first
                        # a cell and its neighbour (1 m) so a face split over two bins still counts
                        m = (cells >= c) & (cells <= c+1)
                        if m.sum() >= self.min_points and np.ptp(z[m]) >= self.min_height:
                            found = (float(s[m].min()), int(m.sum()), bool(np.ptp(lat[m]) >= self.vehicle_width))
                            break
        if found is None:
            self.history = []
            return None
        self.history = (self.history+[found[0]])[-self.frames:]
        still = len(self.history) == self.frames and max(self.history)-min(self.history) <= self.still_tol
        return found[0], still, found[1], found[2]
