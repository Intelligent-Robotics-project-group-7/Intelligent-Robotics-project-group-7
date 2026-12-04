"""ZH: 复用现有摄像头，启动 robot-CV 检测、深度和可选跟踪。

EN: Reuse existing camera streams for robot-CV detection, depth, and optional tracking.
ZH: 不创建仿真或机器人，也不生成导航目标或记录确认。
EN: This does not spawn a simulator/robot or generate navigation targets/recording acknowledgements.
"""

import hashlib
import json
from pathlib import Path
import subprocess
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


POSE_MODEL = 'downloads/phase2/models/yolo26x-pose.onnx'
POSE_MODEL_SHA256 = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'


def start_perception(context):
    """ZH: 验证本地模型并创建纯视觉进程。 EN: Validate the local model and create perception-only processes."""
    cv_dir = Path(LaunchConfiguration('cv_dir').perform(context)).expanduser().resolve()
    model_id = LaunchConfiguration('model').perform(context)
    vision_mode = LaunchConfiguration('vision_mode').perform(context)
    use_mlp = vision_mode == 'mlp'
    depth_script = 'scripts/person_mlp_node.py' if use_mlp else 'scripts/person_depth_node.py'
    # ZH: 限制推理频率与线程数，让虚拟机为仿真和导航保留算力。
    # EN: Limit inference rate and threads to leave VM resources for simulation/navigation.
    max_fps = int(LaunchConfiguration('max_fps').perform(context))
    threads = int(LaunchConfiguration('threads').perform(context))
    if max_fps < 1 or threads < 1:
        raise RuntimeError('ZH: max_fps 和 threads 必须为正整数。 EN: max_fps and threads must be positive integers.')
    required = (
        'config/person_detection.yaml',
        'config/person_models.json',
        'scripts/person_models.py',
        'scripts/person_detection_adapter.py',
        depth_script,
        'scripts/person_tracking_node.py',
    )
    for relative in required:
        if not (cv_dir / relative).is_file():
            raise RuntimeError(
                f'ZH: 缺少文件；cv_dir 应指向 robot-CV。 EN: Missing file; cv_dir must point to robot-CV: {cv_dir / relative}'
            )

    detector = {'use_sim_time': True, 'detection.max_fps': max_fps, 'detection.n_threads': threads}
    if use_mlp:
        model_id = 'yolo26x-pose'
        detector['detection.model_type'] = 'Pose'
        detector['detection.model_path'] = str(validate_pose_assets(cv_dir))
        # The Pose plugin uses one cutoff for boxes and joints. Keep low-score
        # joint features; the adapter and MLP still filter person boxes at 0.25.
        detector['detection.threshold'] = 0.0001
    else:
        detector['detection.model_path'] = validate_detection_model(cv_dir, model_id)

    # ZH: 所有进程继承当前终端已加载的原生 ROS 和 yolo_ros 环境。
    # EN: All processes inherit the native ROS/yolo_ros environment sourced in this terminal.
    ros_arguments = ['--ros-args', '-p', 'use_sim_time:=true']
    return [
        LogInfo(msg=f'ZH: 启动现有图像源的视觉处理。 EN: Starting perception on existing camera streams: {cv_dir} / {model_id} / {vision_mode}'),
        Node(
            package='yolo_ros',
            executable='yolo_node',
            namespace='yolo',
            name='yolo_node',
            parameters=[str(cv_dir / 'config/person_detection.yaml'), detector],
            output='screen',
        ),
        ExecuteProcess(
            cmd=[sys.executable, str(cv_dir / 'scripts/person_detection_adapter.py'), *ros_arguments],
            output='screen',
        ),
        ExecuteProcess(
            cmd=[sys.executable, str(cv_dir / depth_script), *ros_arguments],
            output='screen',
        ),
        ExecuteProcess(
            cmd=[sys.executable, str(cv_dir / 'scripts/person_tracking_node.py'), *ros_arguments],
            condition=IfCondition(LaunchConfiguration('tracking')),
            output='screen',
        ),
    ]


def validate_detection_model(cv_dir, model_id):
    catalog = json.loads((cv_dir / 'config/person_models.json').read_text(encoding='utf-8'))
    if model_id not in catalog['models']:
        raise RuntimeError(
            f'ZH: 未知模型。 EN: Unknown model {model_id}; available: {list(catalog["models"])}'
        )

    # ZH: 调用现有工具检查模型和校验和；本 launch 不下载文件。
    # EN: Use the existing helper to validate the model/checksum; this launch does not download files.
    result = subprocess.run(
        [sys.executable, str(cv_dir / 'scripts/person_models.py'), 'path', model_id],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(
            'ZH: 模型检查失败，请先完成原生视觉安装。 EN: Model validation failed; finish native perception setup first.\n'
            + result.stderr
        )
    model_path = result.stdout.strip()
    if not Path(model_path).is_file():
        raise RuntimeError(f'ZH: 模型不存在。 EN: Model does not exist: {model_path}')
    return model_path


def validate_pose_assets(cv_dir):
    model_path = cv_dir / POSE_MODEL
    weights = cv_dir / 'model_weights/oakd_mlp_119.npz'
    for path in (model_path, weights):
        if not path.is_file():
            raise RuntimeError(f'ZH: 缺少 MLP 模式文件。 EN: Missing MLP mode asset: {path}')
    with model_path.open('rb') as stream:
        digest = hashlib.file_digest(stream, 'sha256').hexdigest()
    if digest != POSE_MODEL_SHA256:
        raise RuntimeError(f'ZH: 姿态模型校验失败。 EN: Pose model checksum mismatch: {model_path}')
    return model_path


def generate_launch_description():
    """ZH: 声明原生视觉启动参数。 EN: Declare native perception launch arguments."""
    return LaunchDescription([
        DeclareLaunchArgument('cv_dir', description='ZH: robot-CV 的绝对路径。 EN: Absolute path to robot-CV.'),
        DeclareLaunchArgument('model', default_value='yolo26n', description='ZH: 深度模式的检测模型名称。 EN: Detector model name for depth mode.'),
        DeclareLaunchArgument('max_fps', default_value='3', description='ZH: 推理发布频率上限，Hz。 EN: Inference/publishing rate cap in Hz.'),
        DeclareLaunchArgument('threads', default_value='2', description='ZH: CPU 推理线程数。 EN: CPU inference thread count.'),
        DeclareLaunchArgument('tracking', default_value='true', choices=['true', 'false'], description='ZH: 启动目标跟踪。 EN: Start target tracking.'),
        DeclareLaunchArgument('vision_mode', default_value='depth', choices=['depth', 'mlp']),
        OpaqueFunction(function=start_perception),
    ])
