"""Person-only object/frame metrics. Proposed IoU policy; not COCO AP or a ROS node."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Truth:
    object_id: int
    bbox: tuple | None
    distance_m: float
    visible_pixels: int


@dataclass(frozen=True)
class Prediction:
    bbox: tuple
    score: float = 1.0
    class_name: str = 'person'


@dataclass(frozen=True)
class Frame:
    tick: int
    stamp_ns: int
    ground_truth: tuple | None
    predictions: tuple | None


@dataclass(frozen=True)
class Policy:
    iou_threshold: float = 0.5
    confidence_threshold: float = 0.25
    max_range_m: float = 30.0
    min_visible_pixels: int = 40


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def box(value):
    if (not isinstance(value, (tuple, list)) or len(value) != 4
            or not all(finite(v) and v >= 0 for v in value)
            or value[0] >= value[2] or value[1] >= value[3]):
        raise ValueError('INVALID_BOX')
    return value


def iou(a, b):
    a, b = box(a), box(b)
    intersection = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    if not finite(union) or union <= 0:
        raise ValueError('INVALID_BOX_AREA')
    return intersection/union


def validate_policy(p):
    if (not finite(p.iou_threshold) or not 0 < p.iou_threshold <= 1
            or not finite(p.confidence_threshold) or not 0 <= p.confidence_threshold <= 1
            or not finite(p.max_range_m) or p.max_range_m <= 0
            or type(p.min_visible_pixels) is not int or p.min_visible_pixels < 1):
        raise ValueError('INVALID_POLICY')


def match(people, predictions, policy):
    # Maximum-cardinality bipartite matching; one prediction and one GT per pair.
    # IoU and GT ID order make candidate traversal deterministic; this is not AP scoring.
    edges = {i: sorted((j for j, gt in enumerate(people)
                       if iou(pred.bbox, gt.bbox) >= policy.iou_threshold),
                      key=lambda j: (-iou(pred.bbox, people[j].bbox), people[j].object_id))
             for i, pred in enumerate(predictions)}
    owner = {}
    def augment(i, visited):
        for j in edges[i]:
            if j in visited:
                continue
            visited.add(j)
            if j not in owner or augment(owner[j], visited):
                owner[j] = i
                return True
        return False
    for i in sorted(edges, key=lambda n: (-predictions[n].score, n)):
        augment(i, set())
    return sorted((i, j) for j, i in owner.items())


def evaluate(frames, policy=Policy()):
    validate_policy(policy)
    rows, first_eligible, first_detection = [], {}, {}
    totals = dict(tp=0, fp=0, fn=0, ignored_predictions=0, eligible_gt=0)
    coverage = dict(input_frames=0, evaluated_frames=0, missing_gt_frames=0, missing_prediction_frames=0)
    previous = None
    exclusions = []
    for frame in frames:
        if (type(frame.tick) is not int or frame.tick < 0 or type(frame.stamp_ns) is not int
                or frame.stamp_ns <= 0 or (previous is not None
                and (frame.tick <= previous[0] or frame.stamp_ns <= previous[1]))):
            raise ValueError('INVALID_OR_NONMONOTONIC_FRAME')
        previous = frame.tick, frame.stamp_ns
        coverage['input_frames'] += 1
        for values in (frame.ground_truth, frame.predictions):
            if values is not None and (not isinstance(values, (tuple, list)) or len(values) > 256):
                raise ValueError('INVALID_OR_TOO_MANY_OBJECTS')
        ids = set()
        usable_gt = []
        for gt in frame.ground_truth or ():
            if (type(gt.object_id) is not int or gt.object_id < 0 or gt.object_id in ids
                    or not finite(gt.distance_m) or gt.distance_m < 0
                    or type(gt.visible_pixels) is not int or gt.visible_pixels < 0):
                raise ValueError('INVALID_OR_DUPLICATE_GT')
            ids.add(gt.object_id)
            degenerate = False
            if gt.bbox is not None or gt.visible_pixels > 0:
                value = gt.bbox
                if (not isinstance(value, (tuple, list)) or len(value) != 4
                        or not all(finite(v) and v >= 0 for v in value)
                        or value[0] > value[2] or value[1] > value[3]):
                    raise ValueError('INVALID_BOX')
                degenerate = value[0] == value[2] or value[1] == value[3]
            reasons = []
            if gt.visible_pixels < policy.min_visible_pixels:
                reasons.append('BELOW_MIN_VISIBLE_PIXELS')
            if degenerate:
                reasons.append('ZERO_AREA_BOX')
            if reasons:
                exclusions.append(dict(tick=frame.tick, gt_id=gt.object_id, reasons=reasons))
            # Nondegenerate, low-visibility GT still suppresses ignored predictions
            # under the existing metric policy; zero-area GT never enters IoU.
            if gt.visible_pixels > 0 and not degenerate:
                usable_gt.append(gt)
        for pred in frame.predictions or ():
            box(pred.bbox)
            if not finite(pred.score) or not 0 <= pred.score <= 1 or not isinstance(pred.class_name, str):
                raise ValueError('INVALID_PREDICTION')
        missing_gt, missing_pred = frame.ground_truth is None, frame.predictions is None
        coverage['missing_gt_frames'] += missing_gt
        coverage['missing_prediction_frames'] += missing_pred
        if missing_gt or missing_pred:
            rows.append(dict(tick=frame.tick, stamp_ns=frame.stamp_ns, status='missing_message',
                             tp=None, fp=None, fn=None, ignored_predictions=None, eligible_gt=None, matches=[]))
            continue
        people = [g for g in usable_gt
                  if g.visible_pixels >= policy.min_visible_pixels and g.distance_m <= policy.max_range_m]
        ignored = [g for g in usable_gt if g not in people]
        selected = [i for i, p in enumerate(frame.predictions)
                    if p.class_name == 'person' and p.score >= policy.confidence_threshold]
        predictions = [frame.predictions[i] for i in selected]
        pairs = match(people, predictions, policy)
        used = {i for i, _ in pairs}
        ignored_count = sum(any(iou(p.bbox, g.bbox) >= policy.iou_threshold for g in ignored)
                            for i, p in enumerate(predictions) if i not in used)
        counts = dict(tp=len(pairs), fp=len(predictions)-len(pairs)-ignored_count,
                      fn=len(people)-len(pairs), ignored_predictions=ignored_count, eligible_gt=len(people))
        for key, value in counts.items():
            totals[key] += value
        coverage['evaluated_frames'] += 1
        for gt in people:
            first_eligible.setdefault(gt.object_id, (frame.tick, frame.stamp_ns))
        for _, j in pairs:
            gt = people[j]
            start_tick, start_stamp = first_eligible[gt.object_id]
            first_detection.setdefault(gt.object_id, dict(tick=frame.tick, stamp_ns=frame.stamp_ns,
                distance_m=gt.distance_m, delay_ticks=frame.tick-start_tick,
                delay_seconds=(frame.stamp_ns-start_stamp)/1e9))
        rows.append(dict(tick=frame.tick, stamp_ns=frame.stamp_ns, status='evaluated', **counts,
            matches=[dict(prediction_index=selected[i], gt_id=people[j].object_id) for i, j in pairs]))
    complete = (coverage['input_frames'] > 0 and not coverage['missing_gt_frames']
                and not coverage['missing_prediction_frames'])
    tp, fp, fn = (totals[n] for n in ('tp', 'fp', 'fn'))
    metrics = dict(precision=tp/(tp+fp) if tp+fp else None,
                   recall=tp/(tp+fn) if tp+fn else None,
                   f1=2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None) if complete else None
    return dict(status='complete' if complete else 'incomplete', policy=dict(vars(policy)), coverage=coverage,
        gt_exclusions=exclusions, gt_excluded_count=len(exclusions),
        counts_on_complete_frames=totals, metrics=metrics,
        per_object=[dict(gt_id=k, first_eligible_tick=v[0], first_detection=first_detection.get(k))
                    for k, v in sorted(first_eligible.items())] if complete else None, frames=rows)
