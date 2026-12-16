"""Plot the robot's path for each goal of a test, optionally over the saved map.

  ros2 run leo_nav_test plot_results <results>_traj.csv [--map <map>.yaml] [--out file.png]

Draws, per run: the path the robot thought it drove (solid), the true path
(dashed, simulation only), the start (circle) and the goal (arrow), labelled
with the run number. The summary table under the plot comes from the matching
<results>.csv. Up to 8 runs per figure; more runs go to extra figures.
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Fixed categorical order (validated reference palette), never cycled.
SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
TEXT = '#333333'
TEXT2 = '#6b6b6b'


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def load_map(yaml_path):
    meta = {}
    with open(yaml_path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.strip()
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(yaml_path), img_path)
    img = plt.imread(img_path)
    if img.ndim == 3:
        img = img[..., 0]
    if img.dtype == np.uint8:          # .pgm loads as 0..255
        img = img / 255.0
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    h, w = img.shape
    return img, (ox, ox + w * res, oy, oy + h * res)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('traj', help='<results>_traj.csv written by nav_test_logger')
    ap.add_argument('--map', help='map .yaml from save_map.sh (frame must match the test)')
    ap.add_argument('--out', help='output PNG (default: next to the CSV)')
    a = ap.parse_args()

    runs = {}
    with open(a.traj) as f:
        for row in csv.DictReader(f):
            runs.setdefault(int(row['run']), []).append(row)
    summary = {}
    res_csv = a.traj.replace('_traj.csv', '.csv')
    if os.path.exists(res_csv):
        with open(res_csv) as f:
            for row in csv.DictReader(f):
                summary[int(row['run'])] = row
    if not runs:
        raise SystemExit('No trajectory samples in ' + a.traj)

    ids = sorted(runs)
    pages = [ids[i:i + len(SERIES)] for i in range(0, len(ids), len(SERIES))]
    base = a.out or a.traj.replace('_traj.csv', '_paths.png')
    mp = load_map(a.map) if a.map else None

    for pi, page in enumerate(pages):
        # Plot limits: every path point, goal and goal-arrow tip (+ margin),
        # or the whole map if one is given. Figure height follows the aspect.
        xs, ys = [], []
        for run in page:
            for r in runs[run]:
                for kx, ky in (('est_x', 'est_y'), ('true_x', 'true_y')):
                    if fnum(r[kx]) is not None:
                        xs.append(fnum(r[kx]))
                        ys.append(fnum(r[ky]))
            g = [fnum(runs[run][-1][k]) for k in ('goal_x', 'goal_y', 'goal_yaw')]
            if None not in g:
                xs += [g[0], g[0] + 0.3 * math.cos(g[2])]
                ys += [g[1], g[1] + 0.3 * math.sin(g[2])]
        if mp is not None:
            x0, x1, y0, y1 = mp[1]
        else:
            m = 0.3
            x0, x1, y0, y1 = min(xs) - m, max(xs) + m, min(ys) - m, max(ys) + m
        aspect = (y1 - y0) / max(x1 - x0, 1e-6)
        plot_w = 6.5
        plot_h = min(max(plot_w * aspect, 2.5), 8.0)
        n_lines = sum(1 for run in page if run in summary)
        text_h = 0.6 + 0.2 * n_lines
        fig_w, fig_h = plot_w + 3.6, plot_h + text_h + 1.0
        fig, ax = plt.subplots(figsize=(fig_w, fig_h))
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        if mp is not None:
            ax.imshow(mp[0], cmap='gray', extent=mp[1], origin='upper', vmin=0, vmax=1,
                      interpolation='nearest', alpha=0.9)
        ax.grid(True, color='#dddddd', linewidth=0.6, zorder=0)
        any_true = False
        for slot, run in enumerate(page):
            rows = runs[run]
            col = SERIES[slot]
            ex = np.array([fnum(r['est_x']) for r in rows], dtype=float)
            ey = np.array([fnum(r['est_y']) for r in rows], dtype=float)
            ax.plot(ex, ey, color=col, linewidth=2, solid_capstyle='round', zorder=3,
                    label=f'Run {run}')
            tx = [fnum(r['true_x']) for r in rows]
            if any(v is not None for v in tx):
                any_true = True
                ty = [fnum(r['true_y']) for r in rows]
                ax.plot([v if v is not None else np.nan for v in tx],
                        [v if v is not None else np.nan for v in ty],
                        color=col, linewidth=1.5, linestyle=(0, (3, 2)), zorder=3)
            ax.plot(ex[0], ey[0], 'o', markersize=8, color=col, markeredgecolor='white',
                    markeredgewidth=2, zorder=4)
            g = (fnum(rows[-1]['goal_x']), fnum(rows[-1]['goal_y']), fnum(rows[-1]['goal_yaw']))
            if None not in g:
                ax.annotate('', xy=(g[0] + 0.3 * math.cos(g[2]), g[1] + 0.3 * math.sin(g[2])),
                            xytext=(g[0], g[1]), zorder=5,
                            arrowprops=dict(arrowstyle='-|>', color=col, lw=2,
                                            shrinkA=0, shrinkB=0))
                ax.plot(g[0], g[1], 's', markersize=8, color=col, markeredgecolor='white',
                        markeredgewidth=2, zorder=5)
                ax.annotate(str(run), (g[0], g[1]), xytext=(8, -14), textcoords='offset points',
                            color=TEXT, fontsize=10, fontweight='bold', zorder=6)
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_xlabel('x (m)', color=TEXT2)
        ax.set_ylabel('y (m)', color=TEXT2)
        ax.tick_params(colors=TEXT2)
        for s in ax.spines.values():
            s.set_color('#cccccc')
        name = os.path.basename(a.traj).replace('_traj.csv', '')
        ax.set_title(f'{name}: robot paths per goal', color=TEXT, loc='left', fontsize=12)
        handles, labels = ax.get_legend_handles_labels()
        from matplotlib.lines import Line2D
        handles += [Line2D([], [], color=TEXT2, lw=2, label='estimated path'),
                    Line2D([], [], color=TEXT2, marker='o', lw=0, label='start'),
                    Line2D([], [], color=TEXT2, marker='s', lw=0, label='goal\n(arrow = heading)')]
        if any_true:
            handles.insert(len(page) + 1, Line2D([], [], color=TEXT2, lw=1.5,
                                                 linestyle=(0, (3, 2)), label='true path (sim)'))
        ax.legend(handles=handles, loc='upper left', bbox_to_anchor=(1.01, 1.0), frameon=False,
                  labelcolor=TEXT, fontsize=9)

        lines = []
        for run in page:
            s = summary.get(run)
            if not s:
                continue
            txt = f'Run {run}: {s["result"]}, {s["duration_s"]} s, {s["path_length_m"]} m driven'
            if s.get('est_err_xy_cm'):
                txt += f', est. error {s["est_err_xy_cm"]} cm / {s["est_err_yaw_deg"]}°'
            if s.get('true_err_xy_cm'):
                txt += f', true error {s["true_err_xy_cm"]} cm / {s["true_err_yaw_deg"]}°'
            if s.get('safety_stops') not in (None, '', '0'):
                txt += f', safety stops {s["safety_stops"]}'
            lines.append(txt)
        if lines:
            fig.text(0.02, 0.15 / fig_h, '\n'.join(lines), fontsize=8.5, color=TEXT, va='bottom',
                     family='monospace')
        fig.subplots_adjust(left=0.8 / fig_w, right=(0.8 + plot_w) / fig_w,
                            top=1 - 0.45 / fig_h, bottom=(text_h + 0.45) / fig_h)
        out = base if len(pages) == 1 else base.replace('.png', f'_{pi + 1}.png')
        fig.savefig(out, dpi=130)
        plt.close(fig)
        print('wrote', out)


if __name__ == '__main__':
    main()
