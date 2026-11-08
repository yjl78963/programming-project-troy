#!/usr/bin/env python3
"""Presentation figures (11/12 mid-term) from the numbers in the report notes (claude/보고서_자료*.md).

Values are typed in from the report tables (section noted per figure) so the figures can be made
without the lab PC CSVs; regenerate from the CSVs (~/pp_runs/sweep_road.csv, control_metrics.csv,
bench_trt_c3_2080ti_all.csv, integ/vel_*.csv) for the final report.

    python3 scripts/plot_report_figures.py --out ~/pp_runs/figures
"""
import argparse
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

# reference palette (dataviz skill, light mode), validated: blue / orange / aqua
BLUE, ORANGE, AQUA = '#2a78d6', '#eb6834', '#1baf7a'
GRAY = '#898781'                     # muted: baselines, "before" bars
INK, INK2 = '#0b0b0b', '#52514e'     # text primary / secondary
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
        'legend.frameon': False})


def note(fig, text):
    fig.text(0.01, 0.01, text, fontsize=9, color=INK2, ha='left', va='bottom')


def detector(out):
    """보고서_자료_3.md §4.4: 8 evaluation bags (Town10 S2·S5×3·S6×2 + R1·R2), 2080 Ti FP16."""
    # (conf, recall %, background FP, zone FP)
    stock = [(0.3, 84.3, 84, 2), (0.5, 76.9, 4, 0), (0.6, 70.6, 1, 0)]
    c1 = [(0.3, 91.3, 391, 5), (0.4, 89.5, 220, 3), (0.5, 88.1, 99, 2), (0.6, 86.0, 30, 0), (0.7, 79.0, 4, 0)]
    c3 = [(0.3, 90.2, 465, 0), (0.4, 88.5, 251, 0), (0.5, 86.4, 106, 0), (0.6, 85.7, 27, 0), (0.7, 84.3, 1, 0)]
    fig, ax = plt.subplots(figsize=(9, 5.4))
    for label, pts, color in (('기존 yolo11n (COCO)', stock, GRAY), ('c1 (Town10 학습)', c1, ORANGE),
                              ('c3 (Town10·01·02 학습, 채택)', c3, BLUE)):
        xs, ys = [p[2] for p in pts], [p[1] for p in pts]
        ax.plot(xs, ys, color=color, lw=2, label=label, zorder=2)
        for c, r, fp, z in pts:
            ax.scatter(fp, r, s=64, zorder=3, color=SURFACE if z else color, edgecolor=color,
                       linewidth=2)
    # chosen setting + conf labels on the c3 curve
    for c, r, fp, z in c3:
        ax.annotate(f'{c:.1f}', (fp, r), textcoords='offset points', xytext=(0, 9), ha='center',
                    fontsize=9, color=INK2)
    ax.annotate('채택: c3 기준 0.6\n85.7% / 오검출 27 / 위험 구역 0', (27, 85.7),
                xytext=(3.0, 90.5), fontsize=10, color=INK, ha='center',
                arrowprops=dict(arrowstyle='-', color=INK2, lw=1, shrinkB=6))
    ax.set_xscale('log')
    ax.set_xlabel('배경 오검출 수 (8개 녹화본 합, 로그 축)')
    ax.set_ylabel('재현율 (%)')
    ax.set_title('같은 오검출 수준에서 직접 학습한 검출기가 더 많이 찾음')
    ax.set_ylim(68, 94)
    ax.scatter([], [], s=64, color=SURFACE, edgecolor=INK2, linewidth=2, label='속이 빈 점 = 위험 구역 오검출 있음')
    ax.legend(loc='lower right', fontsize=10)
    note(fig, '평가 녹화본 8개(학습에 안 쓴 장면), 기준값 0.3~0.7, 숫자 = 신뢰도 기준값. 각 1회, 1틱 ≈ 0.35%p')
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, 'fig_detector_tradeoff.png'), dpi=200)
    plt.close(fig)


def tensorrt(out):
    """보고서_자료_3.md §4.5: c3, RTX 2080 Ti, 1280 input, 300 images, mean / p95 (ms)."""
    rows = [('PyTorch .pt (FP16)', 10.21, 11.72, '86.4% (0.5)'), ('TensorRT FP16', 5.65, 7.34, '86.0% (0.6)'),
            ('TensorRT INT8', 5.06, 6.41, '87.4% (0.5)')]
    fig, ax = plt.subplots(figsize=(9, 3.8))
    names = [r[0] for r in rows][::-1]
    means = [r[1] for r in rows][::-1]
    colors = [BLUE, BLUE, GRAY]
    ax.barh(names, means, color=colors, height=0.5, zorder=2)
    for i, (n, m) in enumerate(zip(names, means)):
        r = next(x for x in rows if x[0] == n)
        cut = '' if n.startswith('PyTorch') else f'  (−{100 * (1 - m / 10.21):.0f}%)'
        ax.text(m + 0.15, i, f'{m:.2f} ms{cut}   p95 {r[2]:.2f} ms', va='center', fontsize=11, color=INK)
    ax.set_xlim(0, 15.5)
    ax.set_xlabel('검출 1장 처리 시간 평균 (ms, 전처리·추론·후처리 포함)')
    ax.set_title('TensorRT 변환으로 검출 시간 절반 (정확도는 같은 수준)')
    ax.grid(axis='y', visible=False)
    note(fig, 'c3 모델, RTX 2080 Ti, 입력 1280, 같은 이미지 300장. 정확도(8개 녹화본, 같은 오검출 수준)는 세 형식이 1틱 안팎으로 같음')
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(os.path.join(out, 'fig_tensorrt.png'), dpi=200)
    plt.close(fig)


def control(out):
    """보고서_자료_2.md §8.1: ctl_route, same target profile, lp (LocalPlanner) vs own v5."""
    rows = [('횡오차 RMS', 0.238, 0.109, 'm'), ('정착 후 속도 오차 RMS', 0.317, 0.120, 'm/s'),
            ('목표 속도 초과', 0.66, 0.36, 'm/s'), ('저크 RMS', 15.4, 4.1, 'm/s³'),
            ('최대 감속 (비상 제외)', 21.8, 6.1, 'm/s²'), ('조향 변화율 RMS', 0.443, 0.147, '1/s')]
    fig, ax = plt.subplots(figsize=(9, 4.8))
    names = [r[0] for r in rows][::-1]
    rel = [100.0 * r[2] / r[1] for r in rows][::-1]
    ax.barh(names, [100] * len(rows), color=GRAY, height=0.62, alpha=0.35, zorder=1,
            label='CARLA 기본 제어기 LocalPlanner = 100')
    ax.barh(names, rel, color=BLUE, height=0.62, zorder=2, label='직접 구현 (Stanley + 저크 제한 프로파일)')
    for i, n in enumerate(names):
        r = next(x for x in rows if x[0] == n)
        ax.text(rel[i] + 1.5, i, f'{r[2]:g} vs {r[1]:g} {r[3]}  (−{100 - rel[i]:.0f}%)', va='center',
                fontsize=10, color=INK)
    ax.set_xlim(0, 118)
    ax.set_xlabel('기본 제어기 대비 (%), 낮을수록 좋음')
    ax.set_title('직접 구현한 제어기: 추종 오차·저크·급감속 크게 줄어듦')
    ax.grid(axis='y', visible=False)
    ax.legend(loc='upper center', fontsize=10, ncol=2, bbox_to_anchor=(0.4, -0.16))
    note(fig, '제어 전용 경로(400 m, 곡선 포함), 같은 시간별 목표 속도, 락스텝 동기, 각 1회. 최대 감속은 변속 순간 포함')
    fig.set_size_inches(9, 5.3)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(out, 'fig_control.png'), dpi=200)
    plt.close(fig)


def delay(out):
    """보고서_자료_5.md §11.5: first detection -> first published object (velocity filled), 0.25x."""
    rows = [('S2 (Town10)', 0.40, 32), ('R1 (Town02)', 0.05, 64), ('R2 (Town01)', 0.15, 64),
            ('S7 첫 아이', 0.15, 64), ('S7 둘째 아이', 0.10, 64)]
    fig, ax = plt.subplots(figsize=(9, 4.2))
    names = [r[0] for r in rows]
    vals = [r[1] for r in rows]
    colors = [GRAY if r[2] == 32 else BLUE for r in rows]
    ax.bar(names, vals, color=colors, width=0.55, zorder=2)
    for i, v in enumerate(vals):
        ax.text(i, v + 0.01, f'{v:.2f} s\n({round(v / 0.05)}틱)', ha='center', va='bottom', fontsize=10, color=INK)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=GRAY, label='LiDAR 32채널 (11/03 녹화본)'),
                       Patch(color=BLUE, label='LiDAR 64채널 (현재 설정)')], loc='upper right', fontsize=10)
    ax.set_ylim(0, 0.52)
    ax.set_ylabel('첫 검출 → 판단 노드에 객체 전달 (s)')
    ax.set_title('LiDAR 64채널로 아이 정보가 판단에 0.25~0.35 s 빨리 전달')
    ax.grid(axis='x', visible=False)
    note(fig, '녹화본 재생 통합 예행연습(0.25배속, 개루프), 각 1회. 32채널은 다른 장면이라 채널 수만 바꾼 대조 실험은 아님. 30 km/h에서 0.3 s ≈ 2.5 m')
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(out, 'fig_delay_64ch.png'), dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='figures')
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    setup()
    for f in (detector, tensorrt, control, delay):
        f(out)
    print('figures ->', out)


if __name__ == '__main__':
    main()
