"""Verified-report plots. UNKNOWN has no bar; provenance remains unverified."""
import hashlib
import json
from pathlib import Path
import tempfile

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt

from . import driving_json as io

METHODS = ('proposed', 'aeb', 'fixed_slow')
LABELS = ('Proposed', 'AEB', 'Fixed slow')
COLORS = ('#0072B2', '#D55E00', '#009E73')
PANELS = (
    ('traversal_time_s', 'Traversal time', 's'),
    ('collision_event_count', 'Collision event records', 'records'),
    ('sampled_stop_clearance_m', 'Sampled stop clearance', 'm'),
    ('traversal_increase_vs_aeb_pct', 'Time increase vs AEB', '%'),
    ('sampled_max_decel_mps2', 'Sampled maximum deceleration', 'm/s^2'),
    ('sampled_max_abs_jerk_mps3', 'Sampled maximum absolute jerk', 'm/s^3'),
    ('processing_mean_ms', 'Declared processing mean', 'ms'),
    ('processing_p95_ms', 'Declared processing p95', 'ms'))


def latest_report(notes):
    paths = list(Path(notes).glob('driving_json_*/evaluations/driving_report_*/summary.json'))
    if not paths:
        raise ValueError('NO_DRIVING_JSON_REPORT: bash scripts/check_driving_json.sh')
    return max(paths, key=lambda p: p.stat().st_mtime_ns).parent


def checked_report(folder):
    folder = Path(folder).expanduser()
    with (folder/'summary.json').open('rb') as stream:
        raw = stream.read(io.MAX_BYTES+1)
    if len(raw) > io.MAX_BYTES:
        raise ValueError('REPORT_TOO_LARGE')
    report = json.loads(raw.decode('utf-8-sig'), object_pairs_hook=io.pairs,
                        parse_float=io.number, parse_constant=io.constant)
    io.keys(report, 'status schema_version input_path input_sha256 input_units source_sha256 comparison', 'report')
    if (report['status'] != 'calculated' or type(report['schema_version']) is not int
            or report['schema_version'] != 1 or report['input_units'] != io.UNITS):
        raise ValueError('INVALID_REPORT_VERSION_STATUS_OR_UNITS')
    sources = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
               for p in (Path(io.core.__file__), Path(io.__file__))}
    if report['source_sha256'] != sources:
        raise ValueError('REPORT_SOURCE_VERSION_MISMATCH: regenerate with evaluate_driving_json.py')
    comparison, snapshot = io.load(folder/'input_snapshot.json')
    if report['input_sha256'] != hashlib.sha256(snapshot).hexdigest():
        raise ValueError('INPUT_SNAPSHOT_HASH_MISMATCH')
    canonical = lambda value: json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)
    if canonical(report['comparison']) != canonical(comparison):
        raise ValueError('REPORT_METRICS_MISMATCH')
    return comparison, raw, snapshot


def panel(ax, values, title, unit):
    known = [i for i, value in enumerate(values) if value is not None]
    ax.bar(known, [values[i] for i in known], color=[COLORS[i] for i in known], width=.62)
    for i, value in enumerate(values):
        if value is None:
            ax.text(i, .06, 'UNKNOWN', transform=ax.get_xaxis_transform(),
                    ha='center', va='bottom', color='#555555', fontsize=8)
        else:
            ax.annotate(f'{value:.3g}', (i, value), xytext=(0, 4 if value >= 0 else -4),
                        textcoords='offset points', ha='center',
                        va='bottom' if value >= 0 else 'top', fontsize=9)
    low, high = min([0.0]+[values[i] for i in known]), max([0.0]+[values[i] for i in known])
    pad = (high-low)*.25 if high > low else 1.0
    ax.set_ylim(low-pad if low < 0 else 0, high+pad)
    ax.set_xlim(-.6, 2.6)
    ax.set_xticks(range(3))
    ax.set_xticklabels(LABELS, fontsize=8)
    ax.set_title(title, fontsize=10)
    ax.set_ylabel(unit, fontsize=9)
    ax.tick_params(axis='y', labelsize=8)
    ax.axhline(0, color='#555555', linewidth=.6)
    ax.grid(axis='y', alpha=.2)
    ax.set_axisbelow(True)


def write_plots(report_dir, output_root):
    comparison, report_raw, snapshot = checked_report(report_dir)
    rows = {row['method']: row for row in comparison['rows']}
    values = {key: [rows[m].get(key) if key == 'traversal_increase_vs_aeb_pct'
                    else rows[m]['metrics'][key] for m in METHODS] for key, _, _ in PANELS}
    unknown = [dict(metric=key, method=METHODS[i]) for key in values
               for i, value in enumerate(values[key]) if value is None]
    output_root = Path(output_root).expanduser()
    output_root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='driving_plot_', dir=output_root))
    origin = comparison['origin']
    title = ('SYNTHETIC EXAMPLE - NOT ALGORITHM PERFORMANCE' if origin == 'synthetic'
             else 'DECLARED '+origin.upper()+' RUNS - PROVENANCE NOT VERIFIED')
    with plt.rc_context({'font.family': 'DejaVu Sans', 'svg.fonttype': 'none'}):
        fig, axes = plt.subplots(2, 4, figsize=(14, 8))
        try:
            for ax, (key, name, unit) in zip(axes.flat, PANELS):
                panel(ax, values[key], name, unit)
            fig.suptitle(title, fontsize=14, y=.98)
            fig.text(.5, .93, 'Single declared run per method; no ranking or target-achievement verdict.',
                     ha='center', fontsize=10)
            fig.text(.5, .025, 'UNKNOWN = missing or not applicable, not zero. Sampled values do not bound between-sample motion.',
                     ha='center', fontsize=9)
            fig.subplots_adjust(left=.065, right=.985, top=.85, bottom=.10, wspace=.48, hspace=.45)
            fig.savefig(out/'comparison.png', dpi=180)
            fig.savefig(out/'comparison.svg')
        finally:
            plt.close(fig)
    (out/'source_summary.json').write_bytes(report_raw)
    (out/'input_snapshot.json').write_bytes(snapshot)
    summary = dict(status='plotted', origin=origin, source_report=str(Path(report_dir).resolve()),
                   input_sha256=hashlib.sha256(snapshot).hexdigest(),
                   source_report_sha256=hashlib.sha256(report_raw).hexdigest(),
                   plot_module_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                   matplotlib_version=matplotlib.__version__,
                   closed_loop_provenance_verified=False, methods=list(METHODS),
                   values=values, unknown=unknown, files=['comparison.png','comparison.svg'])
    (out/'plot_summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    return out, summary
