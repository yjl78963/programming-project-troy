"""Read-only ROS/bag adapter for the proposed person detection metric definition."""
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml
from .detection_metrics_core import Frame, Prediction, Truth, Policy, evaluate

EGO, GT, DET = '/ego/state', '/sim/gt/actors', '/perception/detections'
TYPES = {EGO: 'pp_msgs/msg/EgoState', GT: 'pp_msgs/msg/ActorArray', DET: 'pp_msgs/msg/Detection2DArray'}


def stamp(message):
    s = message.header.stamp
    if s.sec < 0 or not 0 <= s.nanosec < 1_000_000_000:
        raise ValueError('INVALID_STAMP')
    return s.sec*1_000_000_000+s.nanosec


def frame_from_messages(ego, ground_truth=None, detections=None):
    if ego is None or ego.header.frame_id != 'map' or stamp(ego) <= 0:
        raise ValueError('INVALID_EGO_HEADER')
    for message, frame in ((ground_truth, 'map'), (detections, 'camera_front_optical')):
        if message is not None and (message.tick != ego.tick or stamp(message) != stamp(ego)
                                    or message.header.frame_id != frame):
            raise ValueError('TICK_STAMP_OR_FRAME_MISMATCH')
    origin = ego.pose.position
    if not all(math.isfinite(v) for v in (origin.x, origin.y, origin.z)):
        raise ValueError('INVALID_EGO_POSITION')
    truth = None
    if ground_truth is not None:
        truth = []
        for actor in ground_truth.actors:
            if actor.type != 'walker':
                continue
            position = actor.pose.position
            if not all(math.isfinite(v) for v in (position.x, position.y, position.z)):
                raise ValueError('INVALID_GT_POSITION')
            distance = math.hypot(position.x-origin.x, position.y-origin.y)
            truth.append(Truth(actor.carla_id, tuple(float(v) for v in actor.visible_bbox)
                if actor.visible_pixels > 0 else None, distance, actor.visible_pixels))
        truth = tuple(truth)
    predicted = None if detections is None else tuple(Prediction(
        (float(d.x_min), float(d.y_min), float(d.x_max), float(d.y_max)), float(d.score), d.class_name)
        for d in detections.detections)
    return Frame(ego.tick, stamp(ego), truth, predicted)


def evaluate_bag(path, *, visibility_confirmed=False, policy=Policy(), max_messages=100000, max_frames=5000):
    bag = Path(path).expanduser().resolve()
    if (type(visibility_confirmed) is not bool or type(max_messages) is not int or max_messages < 1
            or type(max_frames) is not int or max_frames < 1):
        raise ValueError('INVALID_EVALUATION_OPTIONS')
    metadata = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    for filename in metadata['relative_file_paths']:
        file = (bag/filename).resolve()
        if not file.is_relative_to(bag) or not file.is_file():
            raise ValueError('MISSING_OR_OUTSIDE_BAG_FILE')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if EGO not in types:
        raise ValueError('MISSING_EGO_TOPIC')
    for topic, expected in TYPES.items():
        if topic in types and types[topic] != expected:
            raise ValueError('WRONG_TYPE:'+topic)
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TYPES)))
    messages, order, counts = {t: {} for t in TYPES}, [], {t: 0 for t in TYPES}
    complete, total = True, 0
    while reader.has_next():
        if total >= max_messages or len(order) >= max_frames:
            complete = False
            break
        topic, raw, _ = reader.read_next()
        message = deserialize_message(raw, get_message(TYPES[topic]))
        if message.tick in messages[topic]:
            raise ValueError('DUPLICATE_TICK:'+topic)
        messages[topic][message.tick] = message
        counts[topic] += 1
        total += 1
        if topic == EGO:
            order.append(message.tick)
    if not order and complete:
        raise ValueError('NO_EGO_MESSAGES')
    for topic in (GT, DET):
        if complete and set(messages[topic])-set(messages[EGO]):
            raise ValueError('ORPHAN_MESSAGE:'+topic)
    frames = [frame_from_messages(messages[EGO][tick], messages[GT].get(tick), messages[DET].get(tick))
              for tick in order]
    report = evaluate(frames, policy)
    reasons = []
    if not visibility_confirmed:
        reasons.append('GT_VISIBILITY_UNCONFIRMED')
    if not complete:
        reasons.append('SCAN_LIMIT_REACHED')
    if report['coverage']['missing_gt_frames']:
        reasons.append('GT_MESSAGES_MISSING')
    if report['coverage']['missing_prediction_frames']:
        reasons.append('PREDICTION_MESSAGES_MISSING')
    if reasons:
        report.update(status='incomplete', metrics=None, per_object=None)
    report.update(source_bag=str(bag), selected_topic_counts=counts,
        complete_scan=complete, gt_visibility_confirmed=visibility_confirmed, blocking_reasons=reasons,
        scope='Recorded person detections versus GT; no YOLO inference or control publishing',
        origin='unverified', real_model_performance_evaluated=False)
    return report
