"""Load an explicit, evidence-backed metric-bound contract; absence authorizes no motion."""
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import re


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def geometry_sha(camera,lidar,optical,ground):
    payload=dict(camera=asdict(camera),lidar_to_base=asdict(lidar),
                 base_to_optical=asdict(optical),ground=asdict(ground))
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def load_contract(path):
    if not path:return None
    path=Path(path).expanduser().resolve();data=json.loads(path.read_text())
    if (data.get('schema')!='troy.uncertainty-bound-contract.v1'
            or not isinstance(data.get('scope'),str) or not data['scope']
            or not re.fullmatch('[0-9a-f]{64}',data.get('geometry_sha256',''))
            or any(type(data.get(k)) not in (int,float) or not math.isfinite(data[k]) or data[k]<minimum
                   for k,minimum in [('max_position_error_m',.75),('max_object_speed_mps',5.)])):
        raise ValueError('INVALID_METRIC_BOUND_CONTRACT')
    evidence=data.get('evidence_files')
    if not isinstance(evidence,list) or len(evidence)<2:raise ValueError('METRIC_BOUND_EVIDENCE_REQUIRED')
    paths=set()
    for item in evidence:
        file=(path.parent/item['path']).resolve()
        if (not item.get('description') or file==path or file in paths
                or sha(file)!=item.get('sha256')):raise ValueError('METRIC_BOUND_EVIDENCE_MISMATCH')
        paths.add(file)
    data=dict(data,contract_sha256=sha(path))
    return data
