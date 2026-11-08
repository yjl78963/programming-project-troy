#!/usr/bin/env python3
"""Presentation / report figures from the raw CSVs (lab ~/pp_runs, dorm c3 training run).

    python3 scripts/plot_report_figures.py --runs ~/pp_runs --dorm ~/pp_dorm/pp_runs --out ~/pp_runs/figures

Inputs (skipped with a message when missing):
  sweep_road.csv               8 evaluation bags x 3 models x conf     -> fig_detector_tradeoff.png
  bench_trt_c3_2080ti_all.csv  TensorRT latency (2080 Ti)              -> fig_tensorrt.png
  control_metrics.csv          lp vs own v5 metrics                    -> fig_control.png
  ctl_series/*_lp_*, *_own_v5_*  per-tick speed / accel                -> fig_control_series.png
  lidar32.csv, lidar64.csv     LiDAR hits on the child vs distance     -> fig_lidar_hits.png
  <dorm>/c3_coco/results.csv   c3 training curve                       -> fig_c3_training.png
  64ch delay (no CSV: integ/vel_*.csv analysed by velocity_delay.py, values from 보고서_자료_5 §11.5)
                                                                       -> fig_delay_64ch.png
Colours: reference palette of the dataviz skill (light), validated for blue / orange / aqua.
"""
import argparse
import collections
import csv
import glob
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'
GRAY = '#898781'
INK, INK2 = '#0b0b0b', '#52514e'
SURFACE, GRID = '#fcfcfb', '#e6e5e1'


def setup():
    for name in ('Noto Sans CJK KR', 'Noto Sans KR', 'NanumGothic', 'Malgun Gothic'):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            plt.rcParams['font.family'] = name
            break
    plt.rcParams.update({
        'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'savefig.facecolor': SURFACE,
        'axes.edgecolor': GRID, 'axes.labelcolor': INK2, 'xtick.color': INK2, 'ytick.color': INK2,
        'text.color': INK, 'axes.spines.top': False, 'axes.spines.right': False,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'font.size': 12, 'axes.titlesize': 15, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
        'legend.frameon': False, 'axes.unicode_minus': False})


def note(fig, text):
    fig.text(0.01, 0.01, text, fontsize=9, color=INK2, ha='left', va='bottom')


def rows(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def save(fig, out, name):
    fig.savefig(os.path.join(out, name), dpi=200)
    plt.close(fig)
    print('  ', name)


def detector(runs, out):
    agg = collections.defaultdict(lambda: [0, 0, 0, 0])
    for r in rows(os.path.join(runs, 'sweep_road.csv')):
        m = r['model']
        key = 'c3' if ('best.pt' in m or 'c3' in m) else 'c1' if 'c1' in m else 'stock'
        a = agg[(key, float(r['conf']))]
        a[0] += int(r['visible_ticks'])
        a[1] += int(r['hits'])
        a[2] += int(r['background_fp'])
        a[3] += int(r['zone_fp'])
    confs = [0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    fig, ax = plt.subplots(figsize=(9, 5.4))
    for key, label, color in (('stock', '기존 yolo11n (COCO)', GRAY), ('c1', 'c1 (Town10 학습)', ORANGE),
                              ('c3', 'c3 (Town10·01·02 학습, 채택)', BLUE)):
        pts = []
        for c in confs:
            v, h, fp, z = agg[(key, c)]
            if v:
                pts.append((c, 100.0 * h / v, max(fp, 0.5), z))   # FP 0 drawn at 0.5 (log axis)
        ax.plot([p[2] for p in pts], [p[1] for p in pts], color=color, lw=2, label=label, zorder=2)
        for c, r, x, z in pts:
            ax.scatter(x, r, s=64, zorder=3, color=SURFACE if z else color, edgecolor=color, linewidth=2)
            if key == 'c3':
                ax.annotate(f'{c:.1f}', (x, r), textcoords='offset points', xytext=(0, 9), ha='center',
                            fontsize=9, color=INK2)
    v, h, fp, z = agg[('c3', 0.6)]
    ax.annotate(f'채택: c3 기준 0.6\n{100 * h / v:.1f}% / 오검출 {fp} / 위험 구역 {z}', (fp, 100 * h / v),
                xytext=(4.0, 90.0), fontsize=10, color=INK, ha='center',
                arrowprops=dict(arrowstyle='-', color=INK2, lw=1, shrinkB=6))
    ax.annotate('c1이 더 높은 점은 모두 위험 구역 오검출 있음\n(선택 규칙 ① "위험 구역 오검출 0"에서 탈락)',
                (220, 89.5), xytext=(150, 80.5), fontsize=9.5, color=INK, ha='center',
                arrowprops=dict(arrowstyle='-', color=INK2, lw=1))
    ax.set_xscale('log')
    ax.set_xlabel('배경 오검출 수 (8개 녹화본 합, 로그 축, 0은 0.5 위치)')
    ax.set_ylabel('재현율 (%)')
    ax.set_title('같은 오검출 수준에서 직접 학습한 검출기가 더 많이 찾음')
    ax.scatter([], [], s=64, color=SURFACE, edgecolor=INK2, linewidth=2, label='속이 빈 점 = 위험 구역 오검출 있음')
    ax.legend(loc='lower right', fontsize=10)
    note(fig, '평가 녹화본 8개(학습에 안 쓴 장면: Town10 S2·S5×3·S6×2 + R1·R2), 기준값 0.2~0.7(숫자). 각 1회, 1틱 ≈ 0.35%p')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    save(fig, out, 'fig_detector_tradeoff.png')


def tensorrt(runs, out):
    data = []
    for r in rows(os.path.join(runs, 'bench_trt_c3_2080ti_all.csv')):
        m = r['model']
        name = 'TensorRT INT8' if 'int8' in m else 'TensorRT FP16' if 'fp16' in m else 'PyTorch .pt (FP16)'
        data.append((name, float(r['wall_mean']), float(r['wall_p95']), float(r['infer_mean'])))
    order = ['PyTorch .pt (FP16)', 'TensorRT FP16', 'TensorRT INT8']
    data = sorted(data, key=lambda d: order.index(d[0]))[::-1]
    base = next(d[1] for d in data if d[0].startswith('PyTorch'))
    fig, ax = plt.subplots(figsize=(9, 3.8))
    ax.barh([d[0] for d in data], [d[1] for d in data],
            color=[GRAY if d[0].startswith('PyTorch') else BLUE for d in data], height=0.5, zorder=2)
    for i, (n, m, p95, inf) in enumerate(data):
        cut = '' if n.startswith('PyTorch') else f'  (−{100 * (1 - m / base):.0f}%)'
        ax.text(m + 0.15, i, f'{m:.2f} ms{cut}   p95 {p95:.2f} · 추론만 {inf:.2f} ms', va='center',
                fontsize=10.5, color=INK)
    ax.set_xlim(0, 17.5)
    ax.set_xlabel('검출 1장 처리 시간 평균 (ms, 전처리·추론·후처리 포함)')
    ax.set_title('TensorRT 변환으로 검출 시간 절반 (정확도는 같은 수준)')
    ax.grid(axis='y', visible=False)
    note(fig, 'c3 모델, RTX 2080 Ti, 입력 1280, 같은 이미지 300장. 정확도(8개 녹화본, 같은 오검출 수준)는 세 형식이 1틱 안팎으로 같음')
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    save(fig, out, 'fig_tensorrt.png')


def control(runs, out):
    m = {r['bag']: r for r in rows(os.path.join(runs, 'control_metrics.csv'))}
    lp = next(v for k, v in m.items() if '_lp_' in k)
    own = next(v for k, v in m.items() if '_own_v5_' in k)
    spec = [('횡오차 RMS', 'lat_rms', 'm'), ('정착 후 속도 오차 RMS', 'v_rms', 'm/s'),
            ('목표 속도 초과', 'overshoot', 'm/s'), ('저크 RMS', 'jerk_rms_v', 'm/s³'),
            ('최대 감속 (비상 제외)', 'dec_max_v', 'm/s²'), ('조향 변화율 RMS', 'steer_rate_rms', '1/s')]
    names = [s[0] for s in spec][::-1]
    a = {s[0]: float(lp[s[1]]) for s in spec}
    b = {s[0]: float(own[s[1]]) for s in spec}
    unit = {s[0]: s[2] for s in spec}
    rel = [100.0 * b[n] / a[n] for n in names]
    fig, ax = plt.subplots(figsize=(9, 5.3))
    ax.barh(names, [100] * len(names), color=GRAY, height=0.62, alpha=0.35, zorder=1,
            label='CARLA 기본 제어기 LocalPlanner = 100')
    ax.barh(names, rel, color=BLUE, height=0.62, zorder=2, label='직접 구현 (Stanley + 저크 제한 프로파일)')
    for i, n in enumerate(names):
        ax.text(rel[i] + 1.5, i, f'{b[n]:.3g} vs {a[n]:.3g} {unit[n]}  (−{100 - rel[i]:.0f}%)', va='center',
                fontsize=10, color=INK)
    ax.set_xlim(0, 118)
    ax.set_xlabel('기본 제어기 대비 (%), 낮을수록 좋음')
    ax.set_title('직접 구현한 제어기: 추종 오차·저크·급감속 크게 줄어듦')
    ax.grid(axis='y', visible=False)
    ax.legend(loc='upper center', fontsize=10, ncol=2, bbox_to_anchor=(0.4, -0.16))
    note(fig, '제어 전용 경로(400 m, 곡선 포함), 같은 시간별 목표 속도, 락스텝 동기, 각 1회. 저크·감속은 속도 미분 기준, 최대 감속은 변속 순간 포함')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    save(fig, out, 'fig_control.png')


def control_series(runs, out):
    lp = rows(glob.glob(os.path.join(runs, 'ctl_series', '*_lp_*.csv'))[0])
    own = rows(glob.glob(os.path.join(runs, 'ctl_series', '*_own_v5_*.csv'))[0])
    t0, t1 = 14.0, 27.0
    sel = lambda rs, k: [(float(r['t']), float(r[k])) for r in rs if t0 <= float(r['t']) <= t1]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True, gridspec_kw=dict(height_ratios=[1.3, 1]))
    tgt = sel(lp, 'target')
    a1.step([p[0] for p in tgt], [p[1] * 3.6 for p in tgt], where='post', color=INK2, lw=1.2, ls='--',
            label='목표 속도 (계단)')
    for rs, label, color in ((lp, 'CARLA 기본 제어기', ORANGE), (own, '직접 구현', BLUE)):
        v = sel(rs, 'v')
        a1.plot([p[0] for p in v], [p[1] * 3.6 for p in v], color=color, lw=2, label=label)
        acc = sel(rs, 'a_speed')
        a2.plot([p[0] for p in acc], [p[1] for p in acc], color=color, lw=2)
    a1.set_ylabel('속도 (km/h)')
    a1.set_title('정지 명령: 기본 제어기는 급정거, 직접 구현은 약 3.6 s에 걸쳐 정지')
    a1.legend(loc='upper right', fontsize=10)
    a2.axhline(-3.0, color=INK2, lw=1, ls=':')
    a2.text(t1, -3.0, ' 설계 감속 한계 3 m/s²', va='center', ha='right', fontsize=9, color=INK2,
            bbox=dict(facecolor=SURFACE, edgecolor='none', pad=1))
    a2.set_ylabel('가속도 (m/s², 속도 미분)')
    a2.set_xlabel('시간 (s)')
    a2.set_ylim(-23, 7)
    note(fig, '제어 전용 경로, 같은 목표 속도(30 km/h → 18 s 정지 → 24 s 20 km/h), 14~27 s. 기본 제어기는 브레이크가 거의 켜짐/꺼짐인 CARLA 특성으로 급정거')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    save(fig, out, 'fig_control_series.png')


def lidar(runs, out):
    series = []
    for f, label, color in (('lidar32.csv', '32채널', GRAY), ('lidar64.csv', '64채널 (채택)', BLUE)):
        rs = rows(os.path.join(runs, f))
        i_min = min(range(len(rs)), key=lambda i: float(rs[i]['dist_m']))   # child still ahead
        b = collections.defaultdict(list)
        for r in rs[:i_min + 1]:
            d = float(r['dist_m'])
            if 4.0 <= d < 20.0:
                b[int(d // 2) * 2].append(int(r['lidar_hits']))
        series.append((label, color, sorted((k + 1.0, sum(v) / len(v)) for k, v in b.items())))
    fig, ax = plt.subplots(figsize=(9, 4.6))
    for label, color, pts in series:
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=2, marker='o', ms=7, label=label)
    p32, p64 = series[0][2], series[1][2]
    for (d, a), (_, b) in zip(p32, p64):
        if 9 <= d <= 15:
            ax.text(d, b + 2.5, f'{b:.1f}', ha='center', fontsize=9, color=INK)
            ax.text(d, a - 5.5, f'{a:.1f}', ha='center', fontsize=9, color=INK2)
    ax.axvspan(10, 16, color=BLUE, alpha=0.06, lw=0)
    ax.text(13, 45, '10~16 m: 점 수 약 2배', ha='center', fontsize=10, color=INK)
    ax.invert_xaxis()
    ax.set_xlabel('자차 – 아이 거리 (m, 2 m 구간 평균)')
    ax.set_ylabel('아이 몸에 맞은 LiDAR 점 수')
    ax.set_title('LiDAR 64채널: 처음 맞는 거리(약 16 m)는 같고, 그 안에서 점이 2배')
    ax.legend(loc='upper left', fontsize=10)
    note(fig, 'S2 장면 실시간 실행, 아이가 자차 앞에 있는 틱만, 각 1회. 16 m 밖은 두 설정 모두 0~3개')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    save(fig, out, 'fig_lidar_hits.png')


def training(dorm, out):
    # the dorm copy has NUL bytes from an interrupted write: drop them and any line that does not parse
    raw = open(os.path.join(dorm, 'c3_coco', 'results.csv'), 'rb').read().replace(b'\x00', b'').decode()
    rs = []
    for r in csv.DictReader(raw.splitlines()):
        r = {k.strip(): (v or '').strip() for k, v in r.items() if k}
        try:
            int(r['epoch']), float(r['metrics/mAP50(B)']), float(r['metrics/mAP50-95(B)'])
        except (KeyError, ValueError):
            continue
        rs.append(r)
    ep = [int(r['epoch']) for r in rs]
    m50 = [float(r['metrics/mAP50(B)']) for r in rs]
    m5095 = [float(r['metrics/mAP50-95(B)']) for r in rs]
    best = max(range(len(rs)), key=lambda i: 0.1 * m50[i] + 0.9 * m5095[i])   # ultralytics fitness
    fig, ax = plt.subplots(figsize=(9, 4.4))
    ax.plot(ep, m50, color=BLUE, lw=2, label='mAP50')
    ax.plot(ep, m5095, color=ORANGE, lw=2, label='mAP50-95')
    ax.axvline(ep[best], color=INK2, lw=1, ls=':')
    ax.text(ep[best] + 0.5, 0.47, f'best.pt = epoch {ep[best]}\nmAP50 {m50[best]:.3f}',
            fontsize=10, color=INK, va='center')
    ax.set_xlabel('epoch')
    ax.set_ylabel('검증 mAP (6클래스)')
    ax.set_title('c3 학습 곡선')
    ax.legend(loc='center left', fontsize=10, bbox_to_anchor=(0.03, 0.42))
    missing = sorted(set(range(1, max(ep) + 1)) - set(ep))
    note(fig, (f'epoch {", ".join(map(str, missing))} 기록 손상(파일 쓰기 끊김)으로 빠짐. ' if missing else '') + '검증 = 밤+비(seed24) + 낮·맑음(seed31), 학습 약 4100장, COCO 사전학습 가중치·백본 고정(freeze 10), RTX 5060 Ti')
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    save(fig, out, 'fig_c3_training.png')


def delay(out):
    """보고서_자료_5.md §11.5 (velocity_delay.py on integ/vel_*.csv and 11/03 s2_d25m_r025.csv)."""
    data = [('S2 (Town10)', 0.40, 32), ('R1 (Town02)', 0.05, 64), ('R2 (Town01)', 0.15, 64),
            ('S7 첫 아이', 0.15, 64), ('S7 둘째 아이', 0.10, 64)]
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.bar([d[0] for d in data], [d[1] for d in data], color=[GRAY if d[2] == 32 else BLUE for d in data],
           width=0.55, zorder=2)
    for i, d in enumerate(data):
        ax.text(i, d[1] + 0.01, f'{d[1]:.2f} s\n({round(d[1] / 0.05)}틱)', ha='center', va='bottom',
                fontsize=10, color=INK)
    ax.legend(handles=[Patch(color=GRAY, label='LiDAR 32채널 (11/03 녹화본)'),
                       Patch(color=BLUE, label='LiDAR 64채널 (현재 설정)')], loc='upper right', fontsize=10)
    ax.set_ylim(0, 0.52)
    ax.set_ylabel('첫 검출 → 판단 노드에 객체 전달 (s)')
    ax.set_title('LiDAR 64채널로 아이 정보가 판단에 0.25~0.35 s 빨리 전달')
    ax.grid(axis='x', visible=False)
    note(fig, '녹화본 재생 통합 예행연습(0.25배속, 개루프), 각 1회. 32채널은 다른 장면이라 채널 수만 바꾼 대조 실험은 아님. 30 km/h에서 0.3 s ≈ 2.5 m')
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    save(fig, out, 'fig_delay_64ch.png')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', default='~/pp_runs')
    ap.add_argument('--dorm', default='~/pp_dorm/pp_runs')
    ap.add_argument('--out', default='~/pp_runs/figures')
    a = ap.parse_args()
    runs, dorm, out = (os.path.expanduser(x) for x in (a.runs, a.dorm, a.out))
    os.makedirs(out, exist_ok=True)
    setup()
    print('figures ->', out)
    for f, args in ((detector, (runs, out)), (tensorrt, (runs, out)), (control, (runs, out)),
                    (control_series, (runs, out)), (lidar, (runs, out)), (training, (dorm, out)),
                    (delay, (out,))):
        try:
            f(*args)
        except (OSError, IndexError, StopIteration, KeyError) as e:
            print(f'   skip {f.__name__}: {e}')


if __name__ == '__main__':
    main()
