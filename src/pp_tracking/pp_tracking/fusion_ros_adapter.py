"""Strict ROS geometry/layout conversion. XYZ already uses ROS coordinates."""

import math
import struct

from .fusion_distance_core import Camera, Transform, finite


def stamp_ns(msg):
    return msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec


def header(msg, frame, ego):
    if (msg.header.frame_id != frame or msg.header.stamp.sec < 0
            or not 0 <= msg.header.stamp.nanosec < 1_000_000_000
            or stamp_ns(msg) != stamp_ns(ego)):
        raise ValueError('HEADER_MISMATCH:'+frame)


def transform(source, target, position, quaternion):
    x, y, z, w = (getattr(quaternion, n) for n in ('x', 'y', 'z', 'w'))
    xyz = tuple(getattr(position, n) for n in ('x', 'y', 'z'))
    norm = math.hypot(x, y, z, w)
    if (not all(finite(v) for v in (x, y, z, w)+xyz)
            or abs(norm-1.0) > 0.001):
        raise ValueError('INVALID_POSE_QUATERNION')
    x, y, z, w = (v/norm for v in (x, y, z, w))
    rotation = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    return Transform(source, target, rotation, xyz)


def camera_model(info, image):
    if (image.encoding not in ('bgr8', 'rgb8') or image.width != info.width
            or image.height != info.height or image.step < image.width*3
            or len(image.data) != image.step*image.height
            or info.binning_x not in (0, 1) or info.binning_y not in (0, 1)
            or any((info.roi.x_offset, info.roi.y_offset, info.roi.width, info.roi.height))
            or info.distortion_model not in ('plumb_bob', 'rational_polynomial')
            or any(info.k[i] != 0 for i in (1, 3, 6, 7)) or info.k[8] != 1):
        raise ValueError('UNSUPPORTED_IMAGE_OR_CAMERA')
    return Camera(info.width, info.height, *(float(info.k[i]) for i in (0, 4, 2, 5)),
                  tuple(float(v) for v in info.d))


def xyz_layout(msg, maximum):
    fields = [f for f in msg.fields if f.name in ('x', 'y', 'z')]
    sizes = {7: ('f', 4), 8: ('d', 8)}  # PointField FLOAT32/FLOAT64.
    if (len(fields) != 3 or len({f.name for f in fields}) != 3
            or msg.height < 1 or msg.width*msg.height > maximum or msg.point_step < 1
            or msg.row_step < msg.width*msg.point_step
            or len(msg.data) != msg.row_step*msg.height
            or any(f.datatype not in sizes or f.count != 1 or f.offset < 0
                   or f.offset+sizes[f.datatype][1] > msg.point_step for f in fields)):
        raise ValueError('INVALID_POINTCLOUD_LAYOUT')
    intervals = sorted((f.offset, f.offset+sizes[f.datatype][1]) for f in fields)
    if any(a[1] > b[0] for a, b in zip(intervals, intervals[1:])):
        raise ValueError('OVERLAPPING_POINT_FIELDS')
    return {f.name: f for f in fields}, sizes


def xyz_array(msg, maximum):
    """Validated strided XYZ view, including row padding and endianness."""
    import numpy as np
    fields, sizes = xyz_layout(msg, maximum)
    result = np.empty((msg.height*msg.width, 3), dtype=float)
    for i, name in enumerate(('x', 'y', 'z')):
        field = fields[name]
        dtype = ('>' if msg.is_bigendian else '<')+('f4' if field.datatype == 7 else 'f8')
        view = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                          offset=field.offset, strides=(msg.row_step, msg.point_step))
        result[:, i] = view.reshape(-1)
    return result


def xyz_points(msg, maximum):
    """Decode a validated point record at once, preserving XYZ order and padding."""
    by_name, sizes = xyz_layout(msg, maximum)
    if not msg.width:
        return ()
    ordered = sorted(by_name, key=lambda name: by_name[name].offset)
    parts = ['>' if msg.is_bigendian else '<']
    offset = 0
    for name in ordered:
        field = by_name[name]
        if field.offset > offset:
            parts.append(str(field.offset-offset)+'x')
        code, size = sizes[field.datatype]
        parts.append(code)
        offset = field.offset+size
    if msg.point_step > offset:
        parts.append(str(msg.point_step-offset)+'x')
    reader = struct.Struct(''.join(parts))
    data = memoryview(msg.data)
    records = []
    width_bytes = msg.width*msg.point_step
    for row in range(msg.height):
        start = row*msg.row_step
        records.extend(reader.iter_unpack(data[start:start+width_bytes]))
    if ordered == ['x', 'y', 'z']:
        return tuple(records)
    x, y, z = (ordered.index(name) for name in ('x', 'y', 'z'))
    return tuple((point[x], point[y], point[z]) for point in records)
