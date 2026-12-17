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

    def side_vehicles(self, s0, s1, lat_min=1.4, lat_max=4.5, low=(0.5, 1.5), top=(2.2, 3.4),
                      min_low_len=2.0, max_low_len=14.0, min_top=5, min_top_len=1.0):
        """Vehicles standing beside the ego lane in the last frame (school-zone pass, 12/16):
        on one side, |lateral| in [lat_min, lat_max], a run of 1 m route-s cells with body returns
        (`low` m high) at least `min_low_len` m long (a car body; a pole, trunk or pedestrian is
        thinner) and at least `min_top` returns `top` m high spread over `min_top_len` m (a van, truck
        or bus roof; a 2 m fence or a planter has none). Returns [(s_min, s_max, side, n_top)]."""
        if self.last is None:
            return []
        s, lat, h = self.last
        out = []
        for side in (-1.0, 1.0):
            a = lat*side
            m = (s >= s0) & (s <= s1) & (a >= lat_min) & (a <= lat_max)
            lo = m & (h >= low[0]) & (h <= low[1])
            hi = m & (h >= top[0]) & (h <= top[1])
            if lo.sum() < 4:
                continue
            cells = np.floor(s[lo]).astype(int)
            uc, cnt = np.unique(cells, return_counts=True)
            uc = uc[cnt >= 2]
            if not len(uc):
                continue
            runs, start = [], uc[0]
            for a0, a1 in zip(uc[:-1], uc[1:]):
                if a1-a0 > 2:                    # allow one empty cell inside a body
                    runs.append((start, a0))
                    start = a1
            runs.append((start, uc[-1]))
            for c0, c1 in runs:
                r = lo & (s >= c0) & (s < c1+1)
                ls0, ls1 = float(s[r].min()), float(s[r].max())
                if not (min_low_len <= ls1-ls0 <= max_low_len):
                    continue
                t = hi & (s >= ls0-0.5) & (s <= ls1+0.5)
                if t.sum() >= min_top and np.ptp(s[t]) >= min_top_len:
                    out.append((ls0, ls1, side, int(t.sum())))
        return out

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
        self.processed = getattr(self, 'processed', 0)+1   # frames seen (last None after one = nothing 0.3-5 m high ahead)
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
