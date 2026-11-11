"""Replay recorded detections/points with explicit, verified CameraInfo context.

No Image pixels are created or published. This replay-only adapter replaces the
RGB layout gate (pixels are never read by Fusion) with CameraInfo validation.
It preserves the production PartialPositionFusion computation and publishers.
"""
from copy import deepcopy
import time
from rclpy.time import Time
from tf2_ros import TransformException
from .partial_fusion import PartialObservationFusion
from .fusion_distance_core import Camera, Detection
from .fusion_tracking_core import Frame
from .fusion_ros_adapter import header,stamp_ns,transform,xyz_points


def recorded_camera(info):
    if (info.width<=0 or info.height<=0 or info.binning_x not in (0,1)
            or info.binning_y not in (0,1)
            or any((info.roi.x_offset,info.roi.y_offset,info.roi.width,info.roi.height))
            or info.distortion_model not in ('plumb_bob','rational_polynomial')
            or any(info.k[i]!=0 for i in (1,3,6,7)) or info.k[8]!=1):
        raise ValueError('UNSUPPORTED_RECORDED_CALIBRATION')
    return Camera(info.width,info.height,*(float(info.k[i]) for i in (0,4,2,5)),tuple(float(v) for v in info.d))


class RecordedDetectionFusion(PartialObservationFusion):
    def drain(self):
        if self.pending is None or self.done==self.last_key:return
        ego,received=self.pending
        try:
            header(ego,'map',ego)
            now=self.get_clock().now().nanoseconds
            if stamp_ns(ego)<=0 or now<stamp_ns(ego):raise LookupError('CLOCK_NOT_READY')
            if now-stamp_ns(ego)>self.max_delay*1e9:raise ValueError('EGO_STAMP_STALE')
            messages={}
            for name in ('info','points','detections'):
                key=ego.tick if name=='detections' else stamp_ns(ego)
                value=self.caches[name].get(key)
                if value is None or time.monotonic()-value[1]>=self.timeout:raise LookupError('WAIT_'+name.upper())
                messages[name]=value[0]
            for name,frame in [('info','camera_front_optical'),('points','lidar_top'),('detections','camera_front_optical')]:
                header(messages[name],frame,ego)
            det=messages['detections']
            if det.tick!=ego.tick:raise ValueError('DETECTION_TICK_MISMATCH')
            at=Time.from_msg(ego.header.stamp)
            li=self.buffer.lookup_transform('base_link','lidar_top',at).transform
            op=self.buffer.lookup_transform('camera_front_optical','base_link',at).transform
            make=lambda frame,data:Frame(ego.tick,stamp_ns(ego),frame,data)
            args=dict(ego=make('map',transform('base_link','map',ego.pose.position,ego.pose.orientation)),
                detections=make('camera_front_optical',tuple(Detection(d.class_name,d.score,d.x_min,d.y_min,d.x_max,d.y_max) for d in det.detections)),
                points=make('lidar_top',xyz_points(messages['points'],self.maximum)),
                ground=make('base_link',self.ground_provider(ego)),
                feet=make('camera_front_optical',self.feet_provider(ego,det)),
                camera=recorded_camera(messages['info']),
                lidar_to_base=transform('lidar_top','base_link',li.translation,li.rotation),
                base_to_optical=transform('base_link','camera_front_optical',op.translation,op.rotation))
        except (LookupError,TransformException) as error:
            reason=str(error) if isinstance(error,LookupError) else 'TF_NOT_READY'
            if time.monotonic()-received>=self.timeout:self.finish(ego,reason)
            else:self.wait_reason=reason
            return
        except Exception as error:
            self.finish(ego,str(error));return
        try:
            draft=deepcopy(self.core);result=draft.update(**args)
        except Exception as error:
            self.finish(ego,'CORE_FAILED:'+str(error));return
        if time.monotonic()-received>=self.timeout:
            self.finish(ego,'COMPUTE_DEADLINE');return
        self.core=draft
        if not result.valid:
            self.finish(ego,result.reason+':'+str(result.issues));return
        fresh=[t for t in result.tracking.tracks if t.observed]
        reason='VELOCITY_UNCONFIRMED' if any(not t.reliable or t.velocity is None for t in fresh) else 'PUBLISHED'
        self.finish(ego,reason,preserve=True)
