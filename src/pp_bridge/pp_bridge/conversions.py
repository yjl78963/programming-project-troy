"""CARLA <-> ROS conversions. Only the bridge uses CARLA coordinates (see docs/interfaces.md §5).

CARLA: left-handed (x forward, y right, z up), degrees.
ROS (REP-103): right-handed (x forward, y left, z up), radians.
    position (x, y, z) -> (x, -y, z)
    roll -> roll, pitch -> -pitch, yaw -> -yaw
"""
import math

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, Quaternion, TransformStamped, Vector3


def to_time_msg(t: float) -> TimeMsg:
    sec = int(t)
    nsec = int(round((t - sec) * 1e9))
    if nsec >= 1_000_000_000:
        sec, nsec = sec + 1, nsec - 1_000_000_000
    return TimeMsg(sec=sec, nanosec=nsec)


def euler_to_quat(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def loc_to_ros(loc):
    """carla.Location / Vector3D -> (x, y, z) in ROS."""
    return (loc.x, -loc.y, loc.z)


def vec_to_ros(v) -> Vector3:
    return Vector3(x=v.x, y=-v.y, z=v.z)


def rot_to_ros(rot):
    """carla.Rotation -> (roll, pitch, yaw) in ROS radians."""
    return (math.radians(rot.roll), -math.radians(rot.pitch),
            normalize_angle(-math.radians(rot.yaw)))


def transform_to_pose(tf, z_offset: float = 0.0) -> Pose:
    x, y, z = loc_to_ros(tf.location)
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, z + z_offset
    p.orientation = euler_to_quat(*rot_to_ros(tf.rotation))
    return p


def make_tf(stamp, parent: str, child: str, xyz, q: Quaternion) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    t.transform.rotation = q
    return t


def ros_mount_to_carla(carla, x, y, z, roll_deg, pitch_deg, yaw_deg):
    """Sensor mount given in base_link (ROS, degrees) -> carla.Transform relative to the vehicle."""
    return carla.Transform(
        carla.Location(x=x, y=-y, z=z),
        carla.Rotation(roll=roll_deg, pitch=-pitch_deg, yaw=-yaw_deg),
    )
