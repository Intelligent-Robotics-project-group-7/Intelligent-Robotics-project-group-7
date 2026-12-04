"""Run a retrained native-OAK-D checkpoint on one aligned pose/depth packet."""

import argparse
import json
from pathlib import Path

import numpy as np
import torch

from fit_native_oakd import (
    CHANNELS, COCO, NATIVE_WEIGHT, WIDTHS, build_model, layout, pose_features,
)


def predict(checkpoint, packet):
    saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
    width = saved['input_features']
    if width not in (102, 119):
        raise ValueError('Expected a native 102- or 119-input CV4 checkpoint')
    channels = CHANNELS[:6] if width == 102 else CHANNELS
    if (saved['native_oakd_version'] != 1 or tuple(saved['widths']) != WIDTHS
            or tuple(saved['coco_order']) != COCO or tuple(saved['channels']) != channels
            or saved['depth_encoding'] != 'positive_metres_zero_missing'):
        raise ValueError('Unsupported native OAK-D checkpoint or preprocessing')
    model = build_model(width).eval()
    model.load_state_dict(saved['weights'])
    scaler = tuple(saved['normalization'][key].numpy() for key in ('mean', 'scale', 'available'))
    with np.load(packet, allow_pickle=False) as data:
        nodes, present = pose_features(*(data[name] for name in
            ('keypoints_uvc', 'depth_m', 'k', 'camera_rotation', 'camera_offset_m', 'depth_limits_m')))
    x = layout(nodes.reshape(1, -1), present[None, :], scaler, width)
    with torch.inference_mode():
        xy = model(torch.from_numpy(x))[0].numpy()
    if not np.isfinite(xy).all():
        raise ValueError('The native OAK-D model returned a non-finite coordinate')
    return dict(frame='base_link', xy_m=xy.tolist(), ground_range_m=float(np.linalg.norm(xy)),
                valid_depth_count=int(nodes[:, 6].sum()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--weights', type=Path, default=NATIVE_WEIGHT)
    args = parser.parse_args()
    print(json.dumps(predict(args.weights, args.input), indent=2, allow_nan=False))
