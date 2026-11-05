"""Strict versioned JSON input and reproducible metric reports; no ROS adapter."""
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile

from . import driving_metrics_core as core

UNITS = dict(stamp_ns='ns', speed_mps='m/s', accel_mps2='m/s^2',
             front_clearance_m='m', processing_ns='ns')
MAX_BYTES = 32*1024*1024


def keys(value, expected, where):
    expected = set(expected.split())
    if not isinstance(value, dict) or set(value) != expected:
        raise ValueError('INVALID_FIELDS:' + where + '; expected=' + ','.join(sorted(expected)))


def pairs(values):
    result = {}
    for key, value in values:
        if key in result:
            raise ValueError('DUPLICATE_JSON_KEY:' + key)
        result[key] = value
    return result


def number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError('NONFINITE_JSON_NUMBER:' + value)
    return result


def constant(value):
    raise ValueError('NONFINITE_JSON_CONSTANT:' + value)


def load(path):
    with Path(path).expanduser().open('rb') as stream:
        raw = stream.read(MAX_BYTES+1)
    if len(raw) > MAX_BYTES:
        raise ValueError('INPUT_EXCEEDS_32_MIB')
    data = json.loads(raw.decode('utf-8-sig'), object_pairs_hook=pairs,
                      parse_constant=constant, parse_float=number)
    keys(data, 'schema_version units policy runs', 'root')
    if type(data['schema_version']) is not int or data['schema_version'] != 1:
        raise ValueError('UNSUPPORTED_SCHEMA_VERSION')
    if data['units'] != UNITS:
        raise ValueError('UNITS_MISMATCH')
    keys(data['policy'], 'v_stop_mps stop_hold_s max_sample_gap_s', 'policy')
    policy = core.Policy(**data['policy'])
    if not isinstance(data['runs'], list) or len(data['runs']) != 3:
        raise ValueError('THREE_METHOD_RUNS_REQUIRED')
    runs = []
    for index, item in enumerate(data['runs']):
        where = 'runs['+str(index)+']'
        keys(item, '''run_id method scenario_id condition_id seed origin start_gate finish_gate
                      samples completed collisions collision_log_complete''', where)
        if not isinstance(item['samples'], list):
            raise ValueError('SAMPLES_MUST_BE_ARRAY:' + where)
        samples = []
        for i, sample in enumerate(item['samples']):
            keys(sample, 'tick stamp_ns speed_mps accel_mps2 front_clearance_m processing_ns',
                 where+'.samples['+str(i)+']')
            samples.append(core.Sample(**sample))
        events = item['collisions']
        if events is not None:
            if not isinstance(events, list):
                raise ValueError('COLLISIONS_MUST_BE_ARRAY_OR_NULL:' + where)
            for i, event in enumerate(events):
                keys(event, 'event_id stamp_ns', where+'.collisions['+str(i)+']')
            events = tuple(core.Collision(**event) for event in events)
        values = dict(item, samples=tuple(samples), collisions=events)
        runs.append(core.Run(**values))
    comparison = core.compare(runs, policy)
    comparison.update(start_gate=runs[0].start_gate, finish_gate=runs[0].finish_gate)
    return comparison, raw


def cell(value):
    if value is None:
        return '미확인'
    if type(value) is bool:
        return '예' if value else '아니오'
    if type(value) is float:
        return f'{value:.3f}'
    return str(value).replace('|', '\\|').replace('\n', ' ').replace('\r', ' ')


def write_report(input_path, output_root):
    comparison, raw = load(input_path)
    report = dict(status='calculated', schema_version=1,
                  input_path=str(Path(input_path).expanduser().resolve()),
                  input_sha256=hashlib.sha256(raw).hexdigest(), input_units=dict(UNITS),
                  source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                 for p in (Path(core.__file__), Path(__file__))},
                  comparison=comparison)
    output_root = Path(output_root).expanduser()
    output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='driving_report_', dir=output_root))
    (out/'input_snapshot.json').write_bytes(raw)
    rows = comparison['rows']
    columns = ['run_id', 'method', 'origin', 'scenario_id', 'condition_id', 'seed', 'start_gate', 'finish_gate',
               'completed', 'scope', 'closed_loop_provenance_verified']
    columns += list(rows[0]['metrics'])+['traversal_increase_vs_aeb_pct']
    with (out/'metrics.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            values = {k: comparison[k] for k in ('scenario_id','condition_id','seed','start_gate','finish_gate','scope',
                                                 'closed_loop_provenance_verified')}
            values.update({k: row[k] for k in ('run_id','method','origin','completed')})
            writer.writerow(dict(values, **row['metrics'],
                                 traversal_increase_vs_aeb_pct=row['traversal_increase_vs_aeb_pct']))
    lines = ['# 주행 기록 지표 계산', '',
             '범위: '+cell(comparison['scope']),
             '자료 출처(입력 선언): '+cell(comparison['origin']),
             '입력 SHA-256: '+report['input_sha256'],
             '조건 ID: '+cell(comparison['condition_id']), '',
             '시작/끝 지점(입력 선언): '+cell(comparison['start_gate'])+' / '+cell(comparison['finish_gate']), '',
             '출처와 독립 폐루프 실행 여부는 검증하지 않았다. 자동 순위·목표 달성 판정은 하지 않는다.', '',
             '| 방식 | 도착 완료 | 통과 시간(s) | 충돌 이벤트 | 정지 여유(m) | AEB 대비 시간(%) |',
             '|---|---|---|---|---|---|']
    for row in rows:
        m = row['metrics']
        values = (row['method'], row['completed'], m['traversal_time_s'],
                  m['collision_event_count'], m['sampled_stop_clearance_m'],
                  row['traversal_increase_vs_aeb_pct'])
        lines.append('| '+' | '.join(cell(v) for v in values)+' |')
    lines += ['', '| 방식 | 최대 감속(m/s²) | 최대 jerk(m/s³) | 처리 평균(ms) | 처리 p95(ms) |',
              '|---|---|---|---|---|']
    for row in rows:
        m = row['metrics']
        values = (row['method'], m['sampled_max_decel_mps2'], m['sampled_max_abs_jerk_mps3'],
                  m['processing_mean_ms'], m['processing_p95_ms'])
        lines.append('| '+' | '.join(cell(v) for v in values)+' |')
    lines += ['', '표의 실수는 소수점 셋째 자리까지 표시한다. 원래 계산값과 기록 범위는 summary.json 및 metrics.csv에 저장했다.',
              'JSON null/CSV 빈 칸은 미확인 또는 해당 없음이며 0으로 해석하지 않는다.']
    (out/'report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    (out/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    return out, report
