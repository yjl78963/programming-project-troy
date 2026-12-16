"""Pinhole/LiDAR support estimates, not object centers, tracks or ROS messages."""

from dataclasses import dataclass
from itertools import chain, repeat
import math
from operator import is_
from statistics import median
import sys
from typing import Optional, Tuple

try:
    import numpy as np
except ImportError:
    np = None


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple


@dataclass(frozen=True)
class Transform:
    source: str
    target: str
    rotation: tuple
    translation: tuple

    def apply(self, point):
        return tuple(sum(a*b for a, b in zip(row, point)) + t
                     for row, t in zip(self.rotation, self.translation))


@dataclass(frozen=True)
class Plane:
    normal: tuple
    offset: float


@dataclass(frozen=True)
class Detection:
    class_name: str
    score: float
    xmin: float
    ymin: float
    xmax: float
    ymax: float


@dataclass(frozen=True)
class Policy:
    min_range: float
    max_range: float
    min_height: float
    max_height: float
    min_points: int
    cluster_gap: float
    max_depth_span: float
    min_depth: float


@dataclass(frozen=True)
class Estimate:
    detection_index: int
    class_name: str
    score: float
    num_points: int
    depth_optical: Optional[float]
    range_base: Optional[float]
    support_base: Optional[Tuple[float, float, float]]
    depth_span: Optional[float]
    reason: str


@dataclass(frozen=True)
class Result:
    valid: bool
    complete: bool
    estimates: tuple
    reason: str


def validate_transform(tf, source, target):
    if (not isinstance(tf, Transform) or (tf.source, tf.target) != (source, target)
            or len(tf.rotation) != 3 or any(len(row) != 3 for row in tf.rotation)
            or len(tf.translation) != 3
            or not all(finite(v) for row in tf.rotation for v in row)
            or not all(finite(v) for v in tf.translation)):
        raise ValueError('INVALID_TRANSFORM')
    r = tf.rotation
    if any(abs(sum(a*b for a, b in zip(r[i], r[j])) - (1 if i == j else 0)) > 1e-6
           for i in range(3) for j in range(3)):
        raise ValueError('NON_ORTHONORMAL_ROTATION')
    determinant = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
                   - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
                   + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
    if abs(determinant-1.0) > 1e-6:
        raise ValueError('REFLECTION_NOT_ROTATION')


def _project_scalar_cloud(cloud, camera, lidar_to_base, base_to_optical, ground, p, boxes=None):
    """Compatibility path, including non-float numeric failures."""
    seen = set()
    for point in cloud:
        # A previously accepted XYZ tuple is already finite. Invalid unhashable
        # coordinates still follow the finite-value rejection below.
        try:
            duplicate = point in seen
        except TypeError:
            duplicate = False
        if duplicate or not all(finite(v) for v in point):
            continue
        seen.add(point)
        base = lidar_to_base.apply(point)
        height = sum(a*b for a, b in zip(ground.normal, base)) + ground.offset
        distance = math.hypot(*base)
        # Range/ground rejection does not need the optical transform. Keep the
        # same arithmetic and inclusive boundaries for every retained point.
        if (not all(finite(v) for v in base) or not finite(height)
                or not p.min_height < height <= p.max_height
                or not p.min_range <= distance <= p.max_range):
            continue
        optical = base_to_optical.apply(base)
        if not all(finite(v) for v in optical) or optical[2] <= p.min_depth:
            continue
        u = camera.fx*optical[0]/optical[2] + camera.cx
        v = camera.fy*optical[1]/optical[2] + camera.cy
        if not 0 <= u < camera.width or not 0 <= v < camera.height:
            continue
        yield u, v, optical[2], base, distance


def _is_xyz_array(cloud):
    # float64 (N, 3) array from fusion_ros_adapter.xyz_array (12/16, Kim Jaewon): the same binary64
    # values the struct decoder gives (float32 -> float64 is exact), without building N tuples.
    return (np is not None and isinstance(cloud, np.ndarray) and cloud.dtype == np.float64
            and cloud.ndim == 2 and cloud.shape[1] == 3)


def _all_builtin_floats(cloud):
    if _is_xyz_array(cloud):
        return True
    # C iterators avoid a Python generator invocation for every coordinate;
    # identity checks keep bool/int/subclass and unusual numeric behavior out.
    return all(map(is_, map(type, chain.from_iterable(cloud)), repeat(float)))


def _can_batch_project(cloud, camera, lidar_to_base, base_to_optical, ground, p):
    # Python 3.12 changed sum(float) to compensated summation. This path matches
    # the ordered binary64 additions used by the Humble/Python 3.10 scalar code.
    if (np is None or sys.version_info >= (3, 12) or len(cloud) == 0
            or type(lidar_to_base) is not Transform or type(base_to_optical) is not Transform):
        return False
    values = (camera.fx, camera.fy, camera.cx, camera.cy, ground.offset,
              p.min_height, p.max_height, p.min_range, p.max_range, p.min_depth,
              *ground.normal, *lidar_to_base.translation, *base_to_optical.translation,
              *(v for row in lidar_to_base.rotation for v in row),
              *(v for row in base_to_optical.rotation for v in row))
    return (camera.width <= 2**31 and camera.height <= 2**31
            and all(type(v) is float for v in values)
            and _all_builtin_floats(cloud))


def _project_float_cloud(cloud, camera, lidar_to_base, base_to_optical, ground, p, boxes=None):
    """Batch independent operations; keep scalar operation order and hypot.

    Do not use dot/matmul/FMA or NumPy norm: their reduction/rounding can change
    inclusive gates, cluster membership, or the representative support point.
    """
    xyz = cloud if _is_xyz_array(cloud) else np.fromiter(
        chain.from_iterable(cloud), dtype=np.float64, count=3*len(cloud)).reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if not len(xyz):
        return

    def transform(points, tf):
        return np.column_stack([
            ((0.0 + row[0]*points[:, 0]) + row[1]*points[:, 1])
            + row[2]*points[:, 2] + t
            for row, t in zip(tf.rotation, tf.translation)])

    # Finite source floats may still overflow during transformation/projection;
    # scalar arithmetic rejects those results without raising a NumPy warning.
    with np.errstate(over='ignore', invalid='ignore', divide='ignore', under='ignore'):
        base = transform(xyz, lidar_to_base)
        n = ground.normal
        height = ((0.0 + n[0]*base[:, 0]) + n[1]*base[:, 1]) + n[2]*base[:, 2] + ground.offset
        keep = (np.isfinite(base).all(axis=1) & np.isfinite(height)
                & (p.min_height < height) & (height <= p.max_height))
        xyz, base = xyz[keep], base[keep]
        # math.hypot uses a different accuracy algorithm from NumPy sqrt/sum.
        distance = np.fromiter((math.hypot(*point) for point in base.tolist()),
                               dtype=np.float64, count=len(base))
        keep = (p.min_range <= distance) & (distance <= p.max_range)
        xyz, base, distance = xyz[keep], base[keep], distance[keep]
        optical = transform(base, base_to_optical)
        keep = np.isfinite(optical).all(axis=1) & (optical[:, 2] > p.min_depth)
        xyz, base, distance, optical = xyz[keep], base[keep], distance[keep], optical[keep]
        u = camera.fx*optical[:, 0]/optical[:, 2] + camera.cx
        v = camera.fy*optical[:, 1]/optical[:, 2] + camera.cy
        keep = (0 <= u) & (u < camera.width) & (0 <= v) & (v < camera.height)
        if boxes is not None:
            owned = np.zeros(len(u), dtype=bool)
            for box in boxes:
                owned |= ((box.xmin <= u) & (u < box.xmax)
                          & (box.ymin <= v) & (v < box.ymax))
            keep &= owned
        # Identical finite XYZ always pass/fail the same numeric gates. Dedup
        # only possible support points, retaining their first original index
        # (and its zero signs), rather than sorting the entire sensor cloud.
        indices = np.flatnonzero(keep)
        _, first = np.unique(xyz[indices], axis=0, return_index=True)
        indices = indices[np.sort(first)]
        for pixel_u, pixel_v, depth, point, radius in zip(
                u[indices].tolist(), v[indices].tolist(), optical[indices, 2].tolist(),
                base[indices].tolist(), distance[indices].tolist()):
            yield pixel_u, pixel_v, depth, tuple(point), radius


def fuse(detections, points, camera, lidar_to_base, base_to_optical, ground, *, policy):
    """Inputs must already be synchronized; points are unique XYZ in ROS lidar_top.

    A valid but incomplete result contains an unresolved entry for every failed box.
    It must not be published as a successfully empty ObjectArray.
    """
    p = policy
    if (not isinstance(p, Policy)
            or not all(finite(v) and v > 0 for v in (p.min_range, p.max_range,
                p.min_height, p.max_height, p.cluster_gap, p.max_depth_span, p.min_depth))
            or p.max_range <= p.min_range or p.max_height <= p.min_height
            or type(p.min_points) is not int or p.min_points < 1):
        raise ValueError('INVALID_POLICY')

    def invalid(reason):
        return Result(False, False, (), reason)

    if any(value is None for value in (detections, points, camera, lidar_to_base, base_to_optical, ground)):
        return invalid('INPUT_NOT_RECEIVED')
    try:
        if (not isinstance(camera, Camera)
                or any(type(v) is not int or v <= 0 for v in (camera.width, camera.height))
                or not all(finite(v) for v in (camera.fx, camera.fy, camera.cx, camera.cy))
                or min(camera.fx, camera.fy) <= 0
                or len(camera.distortion) not in (4, 5, 8)
                or any(not finite(v) or v != 0 for v in camera.distortion)):
            return invalid('UNSUPPORTED_CAMERA')
        validate_transform(lidar_to_base, 'lidar_top', 'base_link')
        validate_transform(base_to_optical, 'base_link', 'camera_front_optical')
        if (not isinstance(ground, Plane) or len(ground.normal) != 3
                or not all(finite(v) for v in ground.normal) or not finite(ground.offset)
                or ground.normal[2] <= 0 or abs(math.hypot(*ground.normal)-1.0) > 1e-6):
            return invalid('INVALID_GROUND_PLANE')
        boxes = tuple(detections)
        cloud = points if _is_xyz_array(points) else tuple(tuple(point) for point in points)
        if any(not isinstance(b, Detection) or not isinstance(b.class_name, str) or not b.class_name
               or not all(finite(v) for v in (b.score, b.xmin, b.ymin, b.xmax, b.ymax))
               or not 0 <= b.score <= 1
               or not 0 <= b.xmin < b.xmax <= camera.width
               or not 0 <= b.ymin < b.ymax <= camera.height for b in boxes):
            return invalid('INVALID_DETECTION')
        if not _is_xyz_array(cloud) and any(len(point) != 3 for point in cloud):
            return invalid('INVALID_POINT_LAYOUT')
    except (TypeError, ValueError, AttributeError) as error:
        return invalid(str(error))
    # No box can own a support point in a received-empty detection frame.
    # Keep all metadata/layout checks above. Restrict the shortcut to decoded
    # builtin floats; other numeric types retain the scalar failure behavior.
    if not boxes and _all_builtin_floats(cloud):
        return Result(True, True, (), 'COMPLETE')
    hits, shared = [[] for _ in boxes], [0 for _ in boxes]
    project = _project_float_cloud if _can_batch_project(
        cloud, camera, lidar_to_base, base_to_optical, ground, p) else _project_scalar_cloud
    if project is _project_scalar_cloud and _is_xyz_array(cloud):
        cloud = tuple(map(tuple, cloud.tolist()))   # scalar path: builtin floats as before
    for u, v, depth, base, distance in project(
            cloud, camera, lidar_to_base, base_to_optical, ground, p, boxes):
        owners = [i for i, b in enumerate(boxes) if b.xmin <= u < b.xmax and b.ymin <= v < b.ymax]
        if len(owners) == 1:
            hits[owners[0]].append((depth, base, distance))
        elif len(owners) > 1:
            for i in owners:
                shared[i] += 1
    estimates = []
    for i, box in enumerate(boxes):
        groups = []
        for hit in sorted(hits[i]):
            if not groups or hit[0]-groups[-1][-1][0] > p.cluster_gap:
                groups.append([])
            groups[-1].append(hit)
        supported = [g for g in groups if len(g) >= p.min_points]
        reason = ('AMBIGUOUS_DEPTH' if len(supported) > 1 else
                  'OVERLAPPING_BOXES' if not supported and shared[i] else 'INSUFFICIENT_POINTS')
        if len(supported) == 1:
            group = supported[0]
            span = group[-1][0]-group[0][0]
            if span <= p.max_depth_span:
                depth = median(h[0] for h in group)
                representative = min(group, key=lambda h: (abs(h[0]-depth), h))
                estimates.append(Estimate(i, box.class_name, box.score, len(group), depth,
                    median(h[2] for h in group), representative[1], span, 'SUPPORTED'))
                continue
            reason = 'DEPTH_SPREAD_TOO_LARGE'
        estimates.append(Estimate(i, box.class_name, box.score, 0, None, None, None, None, reason))
    complete = all(e.reason == 'SUPPORTED' for e in estimates)
    return Result(True, complete, tuple(estimates), 'COMPLETE' if complete else 'UNRESOLVED_DETECTIONS')
