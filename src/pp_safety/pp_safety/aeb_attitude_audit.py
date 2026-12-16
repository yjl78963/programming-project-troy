"""Read-only classification using the same attitude equations/limits as AEB."""
import math


def classify_attitude(quaternion, yaw_rate, *, max_tilt=.02, max_yaw_rate=.05):
    if not all(math.isfinite(v) and v >= 0 for v in (max_tilt,max_yaw_rate)):
        raise ValueError('INVALID_AUDIT_LIMITS')
    x,y,z,w=quaternion
    norm=x*x+y*y+z*z+w*w
    if (not all(math.isfinite(v) for v in (x,y,z,w,yaw_rate)) or abs(norm-1)>1e-3):
        return dict(classification='INVALID_EGO_QUATERNION_OR_RATE',roll=None,pitch=None,yaw_rate=None)
    x,y,z,w=(v/math.sqrt(norm) for v in (x,y,z,w))
    roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))
    pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
    tilt=max(abs(roll),abs(pitch))>max_tilt
    yaw=abs(yaw_rate)>max_yaw_rate
    return dict(classification='TILT_AND_YAW' if tilt and yaw else 'TILT_ONLY' if tilt else
                'YAW_ONLY' if yaw else 'WITHIN_LIMITS',roll=roll,pitch=pitch,yaw_rate=yaw_rate)
