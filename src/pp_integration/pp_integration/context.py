"""Context providers agreed for the 11/11 integration (PR #3 comment, 2026-11-07).

These are the inputs that pp_tracking / pp_planning leave to the caller ("providers").
The values are assumptions, not measurements; they are stated here so one place documents them.

- Ground: flat road, ground plane z = ground_z in base_link (base_link origin is on the ground,
  camera 1.6 m above it via TF). LiDAR ground estimation comes later.
- Feet (PR #3 comment 11/08, item 3): a box whose bottom edge is within `margin_px` of the image
  bottom is cut off by the frame -> feet not visible (FootEvidence(False, True)); otherwise feet
  visible and on the ground (flat-ground model). margin_px < 0 = every box visible (11/07
  rehearsal). Known limit: feet hidden by an object (lower body occluded, box not at the image
  edge) still count as visible and give a too-far distance.
- Road edge (Risk, 27 (5)): edge distance and speed toward the road are computed from the
  pedestrian's lateral offset to the route (lane centre) with lane_width / left_lanes / right_lanes
  (right_lanes: lanes right of the ego lane, S6 inner lane = 1, default 0). No message
  change: S2 has no crosswalk. Crosswalk zones (S1, S3) come later as an agreement proposal.
- Rule (27 (7)): unsignalled school-zone crosswalk stop does not apply in S2 -> always False.
"""

import math

from pp_tracking.fusion_distance_core import Plane
from pp_tracking.fusion_tracking_core import FootEvidence


def flat_ground(ground_z=0.0):
    plane = Plane((0.0, 0.0, 1.0), -float(ground_z))
    return lambda ego: plane


def feet_on_ground():
    return lambda ego, det: [FootEvidence(True, True)] * len(det.detections)


def feet_bottom_edge(height_getter, margin_px=2.0):
    """feet_provider(ego, det): feet hidden when the box bottom is within margin_px of the image bottom.

    height_getter() -> image height in px (camera_info), or None when unknown. Unknown height
    gives feet not confirmed (visible=None) for every box rather than a guess.
    """
    margin = float(margin_px)
    if margin < 0.0:
        return feet_on_ground()

    def provider(ego, det):
        height = height_getter()
        if not height:
            return [FootEvidence(None, True)] * len(det.detections)
        return [FootEvidence(not (d.y_max >= height - margin), True) for d in det.detections]

    return provider


def road_edges(lane_width, left_lanes, right_lanes=0):
    """Return (right_edge, left_edge) as positive distances from the lane centre (m)."""
    half = float(lane_width) / 2.0
    return (half + float(right_lanes) * float(lane_width),
            half + float(left_lanes) * float(lane_width))


def road_edge_context(route_getter, lane_width, left_lanes, right_lanes=0):
    """road_provider(obj, ego) -> (distance to the roadway edge >= 0, speed toward the road).

    ROS y is left, so lateral < 0 is the right (curb) side. A pedestrian already inside the
    roadway gets distance 0. Speed toward the road is positive when moving toward the lane centre.
    """
    right, left = road_edges(lane_width, left_lanes, right_lanes)

    def provider(obj, ego):
        route = route_getter()
        if route is None:
            return None, None
        _, lateral, _, v_lat = route.project(obj.position, obj.velocity)
        if lateral < 0.0:
            edge, toward = -lateral - right, v_lat
        else:
            edge, toward = lateral - left, -v_lat
        if not (math.isfinite(edge) and math.isfinite(toward)):
            return None, None
        return max(0.0, edge), toward

    return provider
