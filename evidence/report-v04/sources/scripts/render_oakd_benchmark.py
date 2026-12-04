"""Render original-depth and MLP comparisons from measured paired RGB-D frames."""

import argparse
from html import escape
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np


METHODS = {
    'main_depth_320': ('原深度 · 320', '#d7791f'),
    'mlp_320': ('MLP · 320', '#078486'),
    'mlp_640': ('MLP · 640', '#6e59bc'),
}
JOINTS = (
    '鼻', '左眼', '右眼', '左耳', '右耳', '左肩', '右肩', '左肘', '右肘',
    '左腕', '右腕', '左髋', '右髋', '左膝', '右膝', '左踝', '右踝',
)
SKELETON = (
    (1, 2), (1, 3), (2, 4), (3, 5), (6, 7), (6, 8), (8, 10),
    (7, 9), (9, 11), (6, 12), (7, 13), (12, 13), (12, 14), (14, 16),
    (13, 15), (15, 17),
)
BLUE = '#68dcff'
AMBER = '#ffbf52'
GREEN = '#21d9b1'
INVALID = '#ff7763'
CASE_NAMES = {
    'frontal_3m': '正面偏左 · 3.04 m',
    'oblique_3m': '斜侧 · 3.20 m',
    'frontal_far_4m5': '较远 · 4.49 m',
    'frontal_near_2m7': '近处 · 2.69 m',
}
STATUS_NAMES = {
    'no_person_box': '未检出人物', 'no_unique_pose': '没有唯一姿态',
    'pose_not_matched_to_actor': '姿态未匹配到原人物',
    'no_joint_depth': '没有关节深度', 'unusable_pose': '姿态不可用',
    'insufficient_depth': '深度样本不足', 'ambiguous_depth': '深度存在多个候选',
    'no_supported_mode': '未找到足够大的深度区域', 'empty_roi': '取样区域为空',
}


def setup_font():
    path = Path('C:/Windows/Fonts/msyh.ttc')
    if path.is_file():
        font_manager.fontManager.addfont(str(path))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(path)).get_name()
    plt.rcParams.update({'axes.unicode_minus': False, 'figure.facecolor': 'white',
                         'axes.spines.top': False, 'axes.spines.right': False})


def valid(row):
    return row.get('status') == 'valid' and row.get('xy_m') is not None


def case_label(frame):
    return frame.get('case', frame.get('capture_case', ''))


def box_artist(ax, coordinates, color, style='-', width=1.35):
    if coordinates is None:
        return
    x0, y0, x1, y1 = coordinates
    if x1 > x0 and y1 > y0:
        ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, fill=False, edgecolor=color,
                               linewidth=width, linestyle=style))


def shared_crop(frame):
    boxes = []
    for name, method in frame['methods'].items():
        width = 640 if name.endswith('640') else 320
        scale = np.array([width, width*3/4, width, width*3/4])
        for key in ('bbox_xyxy', 'asset_projected_bbox_px'):
            box = method.get(key)
            if box is not None and np.isfinite(box).all():
                boxes.append(np.asarray(box)/scale)
    if not boxes:
        return (0, 0, 1, 1)
    low = np.clip(np.min(boxes, axis=0)[:2], 0, 1)
    high = np.clip(np.max(boxes, axis=0)[2:], 0, 1)
    middle = (high + low)/2
    span = min(1, max(.42, (high-low).max()*1.27))
    lower = np.clip(middle - span/2, 0, 1-span)
    return (*lower, *(lower+span))


def draw_depth(ax, method):
    roi = method.get('roi')
    box_artist(ax, roi, AMBER, '--', 1.7)
    support = method.get('support_pixels_uv')
    if support:
        pts = np.asarray(support)
        ax.scatter(pts[:, 0], pts[:, 1], s=5, color=AMBER, alpha=.36, linewidths=0)
    sample = method.get('selected_pixel_uv')
    if sample:
        ax.scatter(*sample, marker='x', color='black', s=110, linewidths=3, zorder=6)
        ax.scatter(*sample, marker='x', color='white', s=85, linewidths=2, zorder=7)
        z = method.get('depth_z_m')
        label = f'代表像素 · 深度中位数 {z:.2f} m' if z is not None else '代表像素'
        ax.annotate(label, sample, xytext=(8, -13), textcoords='offset points', color='white', fontsize=8,
                    bbox={'facecolor': '#1a1d21', 'edgecolor': 'none', 'alpha': .8, 'pad': 2})


def draw_joints(ax, method):
    points = {int(j['id']): j for j in method.get('joints', [])
              if j.get('u') is not None and j.get('v') is not None and j.get('confidence', 0) > 0}
    for i, j in SKELETON:
        if i in points and j in points:
            a, b = points[i], points[j]
            ax.plot([a['u'], b['u']], [a['v'], b['v']], color=GREEN,
                    linewidth=1, alpha=.67, zorder=4)
    face_offsets = {1: (0, 17), 2: (12, 12), 3: (-12, 12), 4: (18, 4), 5: (-18, 4)}
    for index, point in points.items():
        if not point.get('in_image', True):
            continue
        uv = (point['u'], point['v'])
        good = point.get('depth_valid', False)
        color = GREEN if good else INVALID
        if good:
            ax.scatter(*uv, s=23, c=color, linewidths=0, zorder=5)
        else:
            ax.scatter(*uv, marker='x', s=23, c=color, linewidths=1.2, zorder=5)
        offset = face_offsets.get(index, (9 if index % 2 == 0 else -9, -4))
        ax.annotate(str(index), uv, xytext=offset, textcoords='offset points', color='white',
                    ha='center', va='center', fontsize=7.4, zorder=6,
                    arrowprops={'arrowstyle': '-', 'color': color, 'lw': .65},
                    bbox={'boxstyle': 'round,pad=.10', 'facecolor': '#18303b', 'edgecolor': 'none', 'alpha': .87})


def draw_camera(ax, frame, name, crop):
    method = frame['methods'][name]
    label, color = METHODS[name]
    image = cv2.imread(str(method['image_path']))
    if image is None:
        raise OSError(f"Could not read {method['image_path']}")
    height, width = image.shape[:2]
    ax.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB), interpolation='nearest')
    box = method.get('bbox_xyxy')
    box_artist(ax, box, BLUE)
    if name.startswith('main'):
        draw_depth(ax, method)
    else:
        draw_joints(ax, method)
    if valid(method):
        x, y = method['xy_m']
        subtitle = f'X {x:+.3f} m   Y {y:+.3f} m   误差 {method["xy_error_cm"]:.2f} cm'
    else:
        subtitle = f'本帧无有效 XY · {STATUS_NAMES.get(method["status"], method["status"])}'
    ax.set_title(f'{label}×240' if width == 320 else label+'×480', color=color, fontweight='bold', pad=19)
    ax.text(.5, 1.015, subtitle, transform=ax.transAxes, ha='center', va='bottom', fontsize=8.5,
            color='#334155')
    ax.set_xlim(crop[0]*width, crop[2]*width)
    ax.set_ylim(crop[3]*height, crop[1]*height)
    ax.set_axis_off()


def draw_xy(ax, frame):
    truth = np.asarray(frame['base_link_mesh_center_m'][:2])
    offsets = []
    ax.scatter(0, 0, marker='+', s=105, linewidths=2, color='#172538', zorder=4, label='重建参考点')
    markers = ('o', 's', 'D')
    for (name, (label, color)), marker in zip(METHODS.items(), markers, strict=True):
        actual = frame['methods'][name]
        if not valid(actual):
            continue
        dx, dy = (np.asarray(actual['xy_m'])-truth)*100
        offsets.append(max(abs(dx), abs(dy)))
        ax.plot([0, dy], [0, dx], linewidth=1, alpha=.45, color=color)
        ax.scatter(dy, dx, marker=marker, facecolor='none', edgecolor=color, linewidth=1.8,
                   s=55, zorder=3, label=label)
    limit = max(4, max(offsets, default=0)*1.16)
    ax.set(xlim=(limit, -limit), ylim=(-limit, limit), aspect='equal',
           xlabel='Y 左向偏差 (cm)', ylabel='X 前向偏差 (cm)')
    ax.grid(alpha=.19)
    ax.legend(fontsize=7.5, loc='upper left', frameon=True)
    ax.set_title(f'底盘平面定位 · 参考 ({truth[0]:.3f}, {truth[1]:.3f}) m', fontsize=10)


def draw_joint_table(ax, frame, start, end):
    results = [frame['methods'][key] for key in ('mlp_320', 'mlp_640')]
    indexed = [{int(j['id']): j for j in result.get('joints', [])} for result in results]
    rows = []
    for i in range(start, end):
        def depth_text(item):
            if item and item.get('depth_valid') and item.get('depth_m') is not None:
                return f"{item['depth_m']:.2f} m"
            return '—'
        rows.append([f'{i:02d}  {JOINTS[i-1]}', *[depth_text(data.get(i)) for data in indexed]])
    table = ax.table(cellText=rows, colLabels=['COCO 点', '320 深度', '640 深度'],
                     cellLoc='center', colWidths=[.37, .30, .30], bbox=(0, .01, 1, .98))
    table.auto_set_font_size(False)
    table.set_fontsize(8)
    for (row, col), cell in table.get_celld().items():
        cell.set_edgecolor('white')
        cell.set_facecolor('#e3ebf2' if row == 0 else '#f4f7fa' if row % 2 else '#ebf1f5')
        if row == 0:
            cell.set_text_props(weight='bold', color='#22354d')
        elif col > 0 and rows[row-1][col] == '—':
            cell.set_text_props(color='#b84b3a')
    ax.set_axis_off()


def render_frame(frame, destination):
    figure = plt.figure(figsize=(14, 8.8), layout='constrained')
    grid = figure.add_gridspec(2, 3, height_ratios=(1.42, 1))
    crop = shared_crop(frame)
    for i, name in enumerate(METHODS):
        draw_camera(figure.add_subplot(grid[0, i]), frame, name, crop)
    draw_xy(figure.add_subplot(grid[1, 0]), frame)
    draw_joint_table(figure.add_subplot(grid[1, 1]), frame, 1, 10)
    draw_joint_table(figure.add_subplot(grid[1, 2]), frame, 10, 18)
    time = frame['timestamp_ns']/1e9
    location = CASE_NAMES.get(case_label(frame), case_label(frame))
    figure.suptitle(f'同一时刻的三种定位输出  ·  {location}  ·  仿真 {time:.3f} s', weight='bold')
    figure.legend(
        handles=[
            Line2D([], [], color=BLUE, label='检测框'),
            Line2D([], [], color=AMBER, linestyle='--', label='躯干取样区域 / 选中深度支撑像素'),
            Line2D([], [], color=GREEN, marker='o', label='有效关节深度'),
            Line2D([], [], color=INVALID, marker='x', linestyle='None', label='关节深度无效'),
        ],
        loc='outside lower center', ncol=4, fontsize=8, frameon=False,
    )
    figure.savefig(destination, dpi=121)
    plt.close(figure)


def render_summary(frames, destination):
    cases = list(dict.fromkeys(case_label(frame) for frame in frames))
    grouped = [[f for f in frames if case_label(f) == case] for case in cases]
    figure, (err, coverage) = plt.subplots(2, 1, figsize=(10, 7.8), layout='constrained')
    offsets = [-.24, 0, .24]
    for (name, (label, color)), offset in zip(METHODS.items(), offsets, strict=True):
        for i, group in enumerate(grouped):
            common = [f for f in group if all(valid(value) for value in f['methods'].values())]
            errors = [f['methods'][name]['xy_error_cm'] for f in common]
            position = i+offset
            if errors:
                err.scatter(position + np.linspace(-.047, .047, len(errors)), errors,
                            s=13, color=color, alpha=.45)
                err.scatter(position, np.mean(errors), color=color, marker='D', s=43,
                            label=label if i == 0 else None)
            amount = sum(valid(f['methods'][name]) for f in group)
            percent = 100 * amount/len(group)
            coverage.bar(position, percent, width=.19, color=color, alpha=.85,
                         label=label if i == 0 else None)
            coverage.annotate(f'{amount}/{len(group)}', (position, percent), (0, 4),
                              textcoords='offset points', ha='center', fontsize=8)
    for ax in (err, coverage):
        ax.set_xticks(range(len(cases)), [CASE_NAMES.get(case, case) for case in cases])
        ax.grid(axis='y', color='#d5dee6', alpha=.65)
        ax.set_axisbelow(True)
        ax.legend(frameon=False, ncol=3, loc='upper right')
    err.set_title('三种方案都有输出的帧 · 实点为逐帧误差，菱形为平均')
    err.set_ylabel('底盘 XY 平面误差 (cm)')
    coverage.set_title('全部有效采集帧 · 定位输出覆盖率')
    coverage.set_ylabel('有效定位比例 (%)')
    coverage.set_ylim(0, 118)
    figure.savefig(destination, dpi=155)
    plt.close(figure)


def render_topdown(groups, destination):
    count = len(groups)
    figure, axes = plt.subplots(2, count, figsize=(4.0*count, 8.6),
                                squeeze=False, layout='constrained')
    truth_all = np.asarray([f['base_link_mesh_center_m'][:2] for group in groups for f in group])
    predicted_all = np.asarray([row['xy_m'] for group in groups for f in group
                                for row in f['methods'].values() if valid(row)])
    positions = np.vstack((truth_all, predicted_all.reshape(-1, 2)))
    front_max = max(3., np.ceil(positions[:, 0].max()*2)/2+.32)
    side_max = max(1.45, np.max(np.abs(positions[:, 1]))+.35)
    peak = max((max(abs(v) for v in np.asarray(row['xy_m'])-f['base_link_mesh_center_m'][:2])
                for group in groups for f in group for row in f['methods'].values() if valid(row)),
               default=0)
    zoom_range = max(6, float(np.ceil(peak*100/5)*5)+1.3)
    markers = ('o', 's', 'D')
    legend = [
        Line2D([], [], color='#243449', marker='^', linestyle='None', label='机器人'),
        Line2D([], [], color='#243449', marker='+', linestyle='None', markersize=10, label='人物网格中心'),
    ]
    legend.extend(Line2D([], [], color=color, marker=marker, linestyle='None', markerfacecolor='none', label=label)
                  for (label, color), marker in zip(METHODS.values(), markers, strict=True))

    for i, group in enumerate(groups):
        overall, zoom = axes[:, i]
        truth = np.asarray([f['base_link_mesh_center_m'][:2] for f in group])
        tx, ty = truth.mean(0)
        location = CASE_NAMES.get(case_label(group[0]), case_label(group[0]))
        overall.set_title(f'{location}\n参考 X={tx:.2f} m，Y={ty:+.2f} m', fontsize=10)
        overall.scatter(0, 0, color='#243449', marker='^', s=85, zorder=4)
        overall.annotate('车头', (0, 0), (0, 11), textcoords='offset points', ha='center', fontsize=8)
        edge = np.tan(np.deg2rad(35.81))*front_max
        overall.plot([0, -edge], [0, front_max], color='#b6c7d4', linestyle='--', linewidth=.8)
        overall.plot([0, edge], [0, front_max], color='#b6c7d4', linestyle='--', linewidth=.8)
        overall.scatter(ty, tx, color='#243449', marker='+', s=115, linewidths=2, zorder=6)
        zoom.scatter(0, 0, color='#243449', marker='+', s=120, linewidths=2, zorder=6)
        zoom.set_title('逐帧误差放大 · 大点为平均偏差', fontsize=9.5)
        for (name, (label, color)), marker in zip(METHODS.items(), markers, strict=True):
            paired = [(np.asarray(f['methods'][name]['xy_m']), reference) for f, reference in zip(group, truth)
                      if valid(f['methods'][name])]
            if not paired:
                continue
            pred = np.asarray([p for p, _ in paired])
            errors = (pred - np.asarray([t for _, t in paired]))*100
            px, py = pred.mean(0)
            dx, dy = errors.mean(0)
            overall.scatter(py, px, marker=marker, facecolors='none', edgecolors=color,
                            s=50, linewidths=1.35, zorder=5)
            zoom.scatter(errors[:, 1], errors[:, 0], marker=marker, c=color,
                         s=15, alpha=.26, linewidths=0)
            zoom.plot([0, dy], [0, dx], color=color, linewidth=1.3, alpha=.68)
            zoom.scatter(dy, dx, marker=marker, facecolors='white', edgecolors=color,
                         s=73, linewidths=1.8, zorder=5)
        overall.set(xlim=(side_max, -side_max), ylim=(-.27, front_max),
                    xlabel='Y · 向左 (m)', ylabel='X · 向前 (m)')
        zoom.set(xlim=(zoom_range, -zoom_range), ylim=(-zoom_range, zoom_range),
                 xlabel='Y 偏差 · 左为正 (cm)', ylabel='X 偏差 · 前为正 (cm)')
        for ax in (overall, zoom):
            ax.set_aspect('equal', adjustable='box')
            ax.grid(alpha=.23)
    figure.suptitle('俯视对照 · 原深度与 MLP 的平面定位点', fontsize=15, weight='bold')
    figure.legend(handles=legend, loc='outside lower center', ncol=5, frameon=False, fontsize=9)
    figure.savefig(destination, dpi=144)
    plt.close(figure)


def render_fps(report, destination):
    runs = json.loads(report.read_text(encoding='utf-8'))['runs']
    figure, ax = plt.subplots(figsize=(8.1, 5.1), layout='constrained')
    max_cap = max(row['detector_cap_fps'] for row in runs)
    ax.plot([0, max_cap], [0, max_cap], '--', color='#a7b7c5', linewidth=1,
            label='实测输出等于设置上限')
    for mode, name in (('depth', 'main_depth_320'), ('mlp', 'mlp_320')):
        label, color = METHODS[name]
        selected = sorted((row for row in runs if row['mode'] == mode),
                          key=lambda row: row['detector_cap_fps'])
        caps = [row['detector_cap_fps'] for row in selected]
        counts = [row['base_xy_track_fps_wall'] for row in selected]
        ax.plot(caps, counts, 'o-', markersize=5.5, color=color, label=label)
        for cap, rate in zip(caps, counts, strict=True):
            ax.annotate(f'{rate:.2f}', (cap, rate), (0, 7 if mode == 'depth' else -13),
                        textcoords='offset points', ha='center', fontsize=9, color=color)
    ax.set(title='原深度与 MLP · 实际可跟踪 XY 输出帧率',
           xlabel='YOLO 设置上限 (帧/墙钟秒)', ylabel='实测有效 XY 轨迹 (帧/墙钟秒)')
    ax.set_xticks(sorted({row['detector_cap_fps'] for row in runs}))
    ax.set_ylim(0, max_cap+.55)
    ax.grid(alpha=.23)
    ax.legend(frameon=False, loc='upper left')
    figure.savefig(destination, dpi=150)
    plt.close(figure)


def write_gallery(groups, directory):
    summary = '<a href="topdown.png">三种定位点的俯视图</a><a href="accuracy.png">各站位 XY 误差和覆盖率</a>'
    if (directory / 'fps.png').is_file():
        summary += '<a href="fps.png">设置帧率与实测输出</a>'
    sections = []
    for i, group in enumerate(groups):
        case = case_label(group[0])
        label = escape(CASE_NAMES.get(case, case))
        cards = []
        for j, frame in enumerate(group, 1):
            stamp = frame['timestamp_ns']
            path = escape(f'{case}/{j:03d}_{stamp}.png', quote=True)
            title = f'第 {j} 帧 · {stamp/1e9:.3f} s'
            cards.append(f'<a href="{path}"><img loading="lazy" src="{path}" alt="{title}">{title}</a>')
        opened = ' open' if i == 0 else ''
        sections.append(f'<details{opened}><summary>{label} · {len(group)} 帧</summary>'
                        f'<div class="frames">{"".join(cards)}</div></details>')
    (directory / 'index.html').write_text(f"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>原人物 RGB-D 逐帧对照</title>
<style>
  body {{font: 16px system-ui,sans-serif; color:#15263a; background:#f4f7fb; margin:24px auto; max-width:1350px; padding:0 16px}}
  h1 {{font-size:27px}} nav, .frames {{display:grid; gap:12px}}
  nav {{grid-template-columns:repeat(auto-fit,minmax(220px,1fr)); margin:18px 0}}
  .frames {{grid-template-columns:repeat(auto-fit,minmax(320px,1fr)); padding-top:14px}}
  a {{background:white; border:1px solid #d6e1eb; border-radius:8px; padding:10px; color:#14547a; text-decoration:none}}
  a:focus, a:hover {{outline:2px solid #167fa7}} img {{display:block; width:100%; margin-bottom:6px}}
  details {{background:#e6edf5; padding:12px; border-radius:8px; margin:14px 0}}
  summary {{cursor:pointer; font-weight:600}}
</style>
<h1>原人物 RGB-D 逐帧对照</h1>
<p>点开每帧查看原方案的取样区域与代表像素、MLP 的 17 个关节深度，以及三种方案的底盘 XY 输出。</p>
<nav>{summary}</nav>
{"".join(sections)}
</html>
""", encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reports', type=Path, nargs='*')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--representative-only', action='store_true')
    parser.add_argument('--fps-report', type=Path)
    args = parser.parse_args()
    if not args.reports and not args.fps_report:
        parser.error('Supply frame reports, an FPS report, or both')
    setup_font()
    args.output.mkdir(parents=True, exist_ok=True)
    groups = []
    for report in args.reports:
        document = json.loads(report.read_text(encoding='utf-8'))
        frames = document['frames']
        for frame in frames:
            frame.setdefault('case', document.get('case', report.stem))
        groups.append(frames)
    if groups:
        render_summary([f for group in groups for f in group], args.output / 'accuracy.png')
        render_topdown(groups, args.output / 'topdown.png')
    for group in groups:
        case = case_label(group[0])
        destination = args.output / case
        destination.mkdir(exist_ok=True)
        matched = [f for f in group if all(valid(value) for value in f['methods'].values())]
        preview = (matched or group)[len(matched or group)//2]
        render_frame(preview, args.output / f'{case}_example.png')
        if not args.representative_only:
            for i, frame in enumerate(group, 1):
                render_frame(frame, destination / f'{i:03d}_{frame["timestamp_ns"]}.png')
    if args.fps_report:
        render_fps(args.fps_report, args.output / 'fps.png')
    if groups and not args.representative_only:
        write_gallery(groups, args.output)


if __name__ == '__main__':
    main()
