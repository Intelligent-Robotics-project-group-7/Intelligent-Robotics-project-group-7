"""Export the verified Ultralytics YOLO26n Pose model for the ROS detector."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import urllib.request

from person_models import ROOT, get_model_path, model_spec, verify_model


MODEL_ID = 'yolo26n-pose'


def export_pose(weights_path):
    spec = model_spec(MODEL_ID)
    destination = ROOT / 'downloads/phase2/models' / spec['file']
    if destination.parent.exists():
        return get_model_path(MODEL_ID)

    import onnx
    from ultralytics import YOLO

    destination.parent.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.pose-export-', dir=destination.parent.parent) as temporary:
        work = Path(temporary)
        weights = work / f'{MODEL_ID}.pt'
        if weights_path is None:
            request = urllib.request.Request(spec['source_url'], headers={'User-Agent': 'TurtleBot4-Perception/1.0'})
            with urllib.request.urlopen(request, timeout=90) as response, weights.open('wb') as output:
                shutil.copyfileobj(response, output)
        else:
            shutil.copyfile(weights_path, weights)
        verify_model(weights, spec['source_sha256'])

        model = YOLO(weights)
        if model.task != 'pose':
            raise RuntimeError(f'Expected a Pose model, got {model.task}')
        exported = Path(model.export(format='onnx', imgsz=640, opset=17, device='cpu',
                                     dynamic=False, simplify=False, nms=False, end2end=False))
        graph = onnx.load(str(exported))
        onnx.checker.check_model(graph)
        shape = [dim.dim_value for dim in graph.graph.output[0].type.tensor_type.shape.dim]
        if shape != [1, 56, 8400] or graph.ir_version > 10:
            raise RuntimeError(f'Expected raw Pose ONNX output [1, 56, 8400] and IR <= 10, got {shape}, {graph.ir_version}')

        bundle = work / 'bundle'
        bundle.mkdir()
        model_file = exported.rename(bundle / destination.name)
        with model_file.open('rb') as stream:
            digest = hashlib.file_digest(stream, 'sha256').hexdigest()
        model_file.with_suffix('.source.json').write_text(json.dumps({
            'source_sha256': spec['source_sha256'], 'onnx_sha256': digest,
            'output_shape': shape, 'ir_version': graph.ir_version,
        }, indent=2) + '\n', encoding='utf-8')
        try:
            bundle.rename(destination.parent)
        except OSError:
            if not destination.parent.exists():
                raise
    return get_model_path(MODEL_ID)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('weights', type=Path, nargs='?', help='Use a local copy of the official weights')
    print(export_pose(parser.parse_args().weights))
