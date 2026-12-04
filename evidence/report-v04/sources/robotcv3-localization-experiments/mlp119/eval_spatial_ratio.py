"""Compare and render the three MLP-B runs on the frozen wide test set."""

import json

import cv2
import numpy as np
import torch
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

from spatial_ratio_experiment import DEST, OUT, SEEDS
from diagnose_spatial_regression import DEST as PREVIOUS, R_EDGES, U_EDGES, model_replay
from train_near import OUT as PRIOR, ROOT, load
from compare_retrained import predict
from inspect_occlusion_clip import relabel
from render_laser import project, render

VERSIONS = ('original', 'before', 'after')
LABELS = ('Before extra data', 'Before ratio change 26.72%', 'After ratio change 24.57%')


def summarize(mask, signed_range, delta):
    results = {}
    for version, r, d in zip(VERSIONS, signed_range[:, :, mask], delta[:, :, mask], strict=True):
        xy = np.linalg.norm(d, axis=-1)
        metrics = dict(range_mae=np.abs(r).mean(axis=1), range_bias=r.mean(axis=1),
                       x_mae=np.abs(d[:, :, 0]).mean(axis=1), y_mae=np.abs(d[:, :, 1]).mean(axis=1),
                       xy_mean=xy.mean(axis=1), xy_p95=np.quantile(xy, .95, axis=1),
                       range_p95=np.quantile(np.abs(r), .95, axis=1))
        results[version] = {f'{name}_cm': dict(mean=float(100 * value.mean()), per_seed=(100 * value).tolist())
                            for name, value in metrics.items()}
    return dict(n=int(mask.sum()), **results)


def heatmaps(radius, u, signed_range, delta):
    fig = Figure(figsize=(13.2, 5.8), layout='constrained', facecolor='white')
    shape = (len(R_EDGES) - 1, len(U_EDGES) - 1)
    absolute = (np.abs(signed_range), np.abs(delta[:, :, :, 1]))
    changes = tuple((error[2] - error[1]).mean(axis=0) * 100 for error in absolute)
    for ax, change, title in zip(fig.subplots(1, 2), changes, ('Ground-range MAE', 'Lateral Y MAE'), strict=True):
        counts = np.zeros(shape, dtype=int)
        values = np.full(shape, np.nan)
        for i, j in np.ndindex(shape):
            group = ((radius >= R_EDGES[i]) & (radius < R_EDGES[i + 1])
                     & (u >= U_EDGES[j]) & (u < U_EDGES[j + 1]))
            counts[i, j] = group.sum()
            if counts[i, j] >= 15:
                values[i, j] = change[group].mean()
        limit = max(1.0, float(np.nanmax(np.abs(values))))
        im = ax.imshow(values, cmap='RdBu_r', vmin=-limit, vmax=limit, aspect='auto')
        fig.colorbar(im, ax=ax, shrink=.8, label='After minus before (cm)')
        for i, j in np.ndindex(shape):
            if counts[i, j] >= 15:
                tint = 'white' if abs(values[i, j]) > .65 * limit else '#243144'
                ax.text(j, i, f'{values[i, j]:+.2f}\nn={counts[i, j]}', ha='center', va='center',
                        color=tint, fontsize=8)
            elif counts[i, j]:
                ax.text(j, i, f'n={counts[i, j]}', ha='center', va='center', fontsize=8, color='#64748b')
        ax.add_patch(Rectangle((2.5, 2.5), 1, 3, fill=False, linewidth=2, color='#cb8a18'))
        ax.set_xticks(range(shape[1]), [f'{a:g}–{b:g}' for a, b in zip(U_EDGES[:-1], U_EDGES[1:])])
        ax.set_yticks(range(shape[0]), [f'{a:g}–{b:g}' for a, b in zip(R_EDGES[:-1], R_EDGES[1:])])
        ax.set(xlabel='YOLO person-box center u (px)', ylabel='True ground range (m)', title=title)
    fig.suptitle('Near share 26.72% → 24.57%  |  Same 2,898 frames and three seeds', fontsize=15)
    fig.savefig(DEST / 'ratio_heatmaps.png', dpi=155)


def draw_example(path, episode, u, truth, preds, signed, seed, file):
    row = dict(episode_id=episode, image_path=path, depth_packet=path.with_suffix('.npz'), mode='clear')
    with np.load(row['depth_packet'], allow_pickle=False) as packet:
        uv, _ = project(np.array([[*truth, 0.]]), packet['k'])
    px, py = np.rint(uv[0]).astype(int)
    panels = []
    for label, xy, error in zip(LABELS, preds, signed, strict=True):
        image, meta = render(row, xy, fixture=([0, 0, 0, 0], {}))
        assert meta['ground_pixel_uv'] is not None
        relabel(image, label, xy)
        if 0 <= px < 640 and 0 <= py < 480:
            cv2.drawMarker(image, (px, py), (76, 213, 255), cv2.MARKER_CROSS, 17, 2, cv2.LINE_AA)
        lines = [
            f'Seed {seed} | True {np.linalg.norm(truth):.3f} m | Pred {np.linalg.norm(xy):.3f} m | Range error {error * 100:+.1f} cm',
            f'Box center u={u:.0f} px | Yellow cross = true ground XY | Green beam = predicted XY',
            f'True X {truth[0]:+.3f} m, Y {truth[1]:+.3f} m | Lateral error {(xy[1]-truth[1])*100:+.1f} cm',
        ]
        footer = np.full((62, image.shape[1], 3), (24, 29, 30), dtype=np.uint8)
        for no, line in enumerate(lines):
            cv2.putText(footer, line, (8, 16 + 18 * no), cv2.FONT_HERSHEY_SIMPLEX,
                        .48, (232, 241, 239), 1, cv2.LINE_AA)
        panels.append(np.vstack((image, footer)))
    if not cv2.imwrite(str(DEST / file), np.hstack(panels)):
        raise OSError(file)


def main():
    torch.set_num_threads(2)
    wide = load(PRIOR / 'wide_reference.npz')
    frozen = load(PREVIOUS / 'paired_tests.npz')
    test = wide['split'] == 'test'
    ids = wide['episode_id'][test]
    truth = wide['ground_truth_xy'][test]
    radius = np.linalg.norm(truth, axis=1)
    u = frozen['box_center_u_px']
    assert len(ids) == 2898 and len(set(ids)) == 2898 and wide['usable'][test].all()
    np.testing.assert_array_equal(ids, frozen['episode_id'])
    np.testing.assert_array_equal(truth, frozen['truth_xy'])
    np.testing.assert_array_equal(SEEDS, frozen['seeds'])
    np.testing.assert_array_equal(radius, frozen['truth_range_m'])

    old, before = model_replay(wide, test)
    np.testing.assert_allclose(old, frozen['old_xy'], atol=1e-6, rtol=1e-6)
    np.testing.assert_allclose(before, frozen['new_xy'], atol=1e-6, rtol=1e-6)
    kwargs = {k: wide[k][test] for k in ('features', 'uv_valid', 'usable')}
    after = []
    for seed in SEEDS:
        new_path = DEST / f'ratio_{seed}.pt'
        new = torch.load(new_path, map_location='cpu', weights_only=True)
        previous = torch.load(OUT / f'spatial_{seed}.pt', map_location='cpu', weights_only=True)
        assert all(torch.equal(value, previous['scaler'][key]) for key, value in new['scaler'].items())
        after.append(predict(new_path, **kwargs))
    preds = np.stack((old, before, after))
    assert preds.shape == (3, 3, 2898, 2) and np.isfinite(preds).all()
    signed_range = np.linalg.norm(preds, axis=-1) - radius
    delta = preds - truth
    primary = (u >= 384) & (u < 512)
    far = (radius >= 4) & (radius < 5.5)
    focus = {
        'all': np.ones(len(ids), dtype=bool),
        'right_4_5p5_u384_512': far & primary,
        'right_4_4p5_u384_512': primary & (radius >= 4) & (radius < 4.5),
        'right_4p5_5_u384_512': primary & (radius >= 4.5) & (radius < 5),
        'right_5_5p5_u384_512': primary & (radius >= 5) & (radius < 5.5),
        'far_right_4_5p5_u512_640': far & (u >= 512) & (u < 640),
        'whole_right_4_5p5_u384_640': far & (u >= 384) & (u < 640),
        'left_4_5p5_u0_256': far & (u >= 0) & (u < 256),
    }
    assert [mask.sum() for mask in list(focus.values())[1:5]] == [603, 362, 195, 46]
    scores = {name: summarize(mask, signed_range, delta) for name, mask in focus.items()}
    previous_report = json.loads((PREVIOUS / 'metrics.json').read_text(encoding='utf-8'))
    files = []
    for index, example in enumerate(previous_report['rendered_examples'], 1):
        (i,) = np.flatnonzero(ids == example['episode_id'])
        path = ROOT / wide['image_path'][test][i]
        assert path == ROOT / example['test_rgb']
        file = f'example_{index}.png'
        draw_example(path, ids[i], u[i], truth[i], preds[:, 0, i], signed_range[:, 0, i], 42, file)
        files.append(dict(episode_id=ids[i], source=example['test_rgb'], file=file,
                          range_m=float(radius[i]), bbox_u_px=float(u[i]),
                          range_errors_cm=(signed_range[:, :, i] * 100).tolist(),
                          y_errors_cm=(delta[:, :, i, 1] * 100).tolist()))
    # Show the median change in the busiest right-side bin for the weaker seed.
    seed_index = SEEDS.index(43)
    change = np.abs(delta[2, seed_index, :, 1]) - np.abs(delta[1, seed_index, :, 1])
    members = np.flatnonzero(focus['right_4_4p5_u384_512'])
    i = members[np.argsort(change[members])[len(members) // 2]]
    path = ROOT / wide['image_path'][test][i]
    file = 'example_y_regression.png'
    draw_example(path, ids[i], u[i], truth[i], preds[:, seed_index, i], signed_range[:, seed_index, i], 43, file)
    y_example = dict(episode_id=ids[i], source=path.relative_to(ROOT).as_posix(), file=file,
                     seed=43, range_m=float(radius[i]), bbox_u_px=float(u[i]),
                     y_errors_cm=(delta[:, seed_index, i, 1] * 100).tolist(),
                     range_errors_cm=(signed_range[:, seed_index, i] * 100).tolist())
    params = []
    for seed in SEEDS:
        row = json.loads((DEST / f'ratio_{seed}_fit.json').read_text(encoding='utf-8'))
        params.append({key: value for key, value in row.items() if key != 'curve'} | {'epochs_ran': len(row['curve'])})
    (DEST / 'metrics.json').write_text(json.dumps(dict(seed_order=SEEDS, version_order=VERSIONS,
        setup=params, slices=scores, rendered_examples=files, y_regression_example=y_example),
        indent=2, allow_nan=False), encoding='utf-8')
    np.savez_compressed(DEST / 'paired_tests.npz', episode_id=ids, truth_xy=truth, truth_range_m=radius,
                        box_center_u_px=u, original_xy=old, before_xy=before, after_xy=after, seeds=SEEDS)
    heatmaps(radius, u, signed_range, delta)
    for name, score in scores.items():
        print(name, score['n'], {key: {v: round(score[v][key]['mean'], 3) for v in VERSIONS}
                                for key in ('range_mae_cm', 'range_bias_cm', 'xy_mean_cm', 'y_mae_cm')})
    print('Same rendered episodes:', [example['episode_id'] for example in files])
    print('Lateral regression example:', y_example)


if __name__ == '__main__':
    main()

