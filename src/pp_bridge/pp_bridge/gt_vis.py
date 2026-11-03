"""Ground-truth visibility from the instance-segmentation camera (evaluation / auto-labeling only).

CARLA 0.9.15 instance segmentation: R = semantic tag, G + 256*B = instance id. The instance id is
NOT the actor id, so segments are matched to actors by projecting each actor's 3D bounding box
into the same camera: a segment belongs to the actor (of a compatible kind) whose projected box
contains most of its pixels. Segments without an actor (e.g. parked cars placed in the map) keep
actor_id 0 but are still published, so auto-labeling covers them.

Pure numpy; the bridge passes the CARLA data in.
"""
import numpy as np

# CARLA 0.9.15 semantic tags (CityScapes palette)
WALKER_TAGS = (12, 13)              # pedestrian, rider
VEHICLE_TAGS = (14, 15, 16, 17, 18, 19)  # car, truck, bus, train, motorcycle, bicycle
GT_TAGS = WALKER_TAGS + VEHICLE_TAGS
MIN_MATCH = 0.5                     # fraction of a segment's pixels inside the projected box


def segments(raw_bgra, height, width, tags=GT_TAGS):
    """-> list of dict(tag, inst, pixels, bbox=[x0, y0, x1, y1], xs, ys) for every instance whose
    semantic tag is in `tags`. One pass over the kept pixels (sorted by instance id)."""
    a = np.frombuffer(raw_bgra, dtype=np.uint8).reshape(height, width, 4)
    tag = a[:, :, 2].ravel()
    keep = np.flatnonzero(np.isin(tag, tags))
    if keep.size == 0:
        return []
    # instance id = G + 256 * B (16 bit). Plain int64 arithmetic only: numpy 1.x raises on
    # uint64 scalar shifts.
    inst = a[:, :, 1].ravel()[keep].astype(np.int64) + 256 * a[:, :, 0].ravel()[keep].astype(np.int64)
    # instance id alone may be shared across tags in theory -> key on (tag, inst)
    key = tag[keep].astype(np.int64) * 65536 + inst
    order = np.argsort(key, kind='stable')
    key, pix = key[order], keep[order]
    cuts = np.flatnonzero(np.diff(key)) + 1
    out = []
    for k, p in zip(np.split(key, cuts), np.split(pix, cuts)):
        ys, xs = np.divmod(p, width)
        kk = int(k[0])
        out.append(dict(tag=kk // 65536, inst=kk % 65536, pixels=int(p.size),
                        bbox=[float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())],
                        xs=xs, ys=ys))
    return out


def project_box(corners_world, world_to_cam, f, cx, cy, width, height, near=0.1):
    """8 world corners (N x 3, CARLA coords) -> projected [x0, y0, x1, y1] clipped to the image,
    or None if fully behind the camera / outside the image. Camera frame (UE): x forward,
    y right, z up."""
    c = np.asarray(corners_world, dtype=np.float64)
    h = np.hstack([c, np.ones((c.shape[0], 1))])
    cam = (world_to_cam @ h.T).T[:, :3]
    if (cam[:, 0] <= near).all():
        return None
    x = np.maximum(cam[:, 0], near)   # corners behind the camera: push to the near plane
    u = cx + f * cam[:, 1] / x
    v = cy - f * cam[:, 2] / x
    x0, x1 = max(0.0, u.min()), min(width - 1.0, u.max())
    y0, y1 = max(0.0, v.min()), min(height - 1.0, v.max())
    if x0 >= x1 or y0 >= y1:
        return None
    return [x0, y0, x1, y1]


def match(segs, actors):
    """segs: from segments(); actors: list of dict(id, kind 'walker'|'vehicle', box, dist).
    Greedy one-to-one by (fraction of segment pixels inside the projected box, nearer first).
    Sets seg['actor'] (0 if none) and returns {actor_id: seg}."""
    cand = []
    for si, s in enumerate(segs):
        kind = 'walker' if s['tag'] in WALKER_TAGS else 'vehicle'
        for a in actors:
            if a['kind'] != kind or a['box'] is None:
                continue
            x0, y0, x1, y1 = a['box']
            inside = ((s['xs'] >= x0) & (s['xs'] <= x1) & (s['ys'] >= y0) & (s['ys'] <= y1)).sum()
            frac = inside / s['pixels']
            if frac >= MIN_MATCH:
                cand.append((-frac, a['dist'], si, a['id']))
    cand.sort()
    used_s, out = set(), {}
    for _, _, si, aid in cand:
        if si in used_s or aid in out:
            continue
        used_s.add(si)
        out[aid] = segs[si]
    for s in segs:
        s['actor'] = 0
    for aid, s in out.items():
        s['actor'] = aid
    return out
