"""ZH: 复用已构建的视觉镜像，启动感知和目标交接，退出时只清理本次容器。
EN: Reuse the built image for perception/handoff and clean up only this invocation's container.
"""

import argparse
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time
import uuid

from group7_bringup.policy import positive, workspace_path


LABEL = 'group7.bringup.token'


def command(arguments, timeout=15):
    return subprocess.run(arguments, capture_output=True, text=True, timeout=timeout, check=False)


def require(arguments, description):
    result = command(arguments)
    if result.returncode:
        raise RuntimeError(description + '\n' + result.stderr.strip())
    return result


def positive_integer(value):
    number = int(value)
    if number < 1:
        raise ValueError('Expected a positive integer')
    return number


def build_run(options, environment, cid_file, token, *, vision_mode='depth'):
    """ZH: 用参数列表构造 Docker 命令，挂载现有模型与只读启动工具。
    EN: Construct an argv command mounting existing models and read-only launch tools.
    """
    root = workspace_path(options.workspace)
    cv = Path(environment.get('GROUP7_CV_DIR', root / 'src/robot-CV')).expanduser().resolve()
    tools = root / 'group7_vision_docker'
    dds = Path(environment.get('GROUP7_CYCLONE_XML', root / 'cyclonedds_group7.xml')).expanduser().resolve()
    share = Path(options.share).resolve()
    required = [cv / 'research_ws_docker/install/local_setup.bash', dds,
                tools / 'perception_only.launch.py', tools / 'auto_rescue_target.py',
                tools / 'auto_target_policy.py', share / 'launch/vision_inside.launch.py']
    for path in required:
        if not path.is_file():
            raise ValueError(f'ZH: 缺少已验证的视觉文件。 EN: Missing existing vision file: {path}')
    if any(',' in str(path) for path in (cv, tools, dds, share)):
        raise ValueError('Docker mount paths cannot contain commas')
    positive(environment.get('GROUP7_VISION_CPUS', '2'))
    shell = (
        'set -e; source /opt/ros/jazzy/setup.bash; '
        'source /workspace/research_ws_docker/install/local_setup.bash; '
        'exec ros2 launch /group7_bringup/vision_inside.launch.py '
        'cv_dir:=/workspace "$@"')
    return [
        'docker', 'run', '--rm', '--init', '--stop-signal', 'SIGINT', '--cidfile', str(cid_file),
        '--name', options.container, '--label', LABEL + '=' + token,
        '--user', f'{os.getuid()}:{os.getgid()}',
        '--network', 'host', '--ipc', 'host',
        '--cap-drop', 'ALL', '--security-opt', 'no-new-privileges', '--pids-limit', '1024',
        '--cpus', environment.get('GROUP7_VISION_CPUS', '2'),
        '--memory', environment.get('GROUP7_VISION_MEMORY', '2g'),
        '--env', 'HOME=/tmp', '--env', 'ROS_HOME=/tmp/.ros', '--env', 'PYTHONUNBUFFERED=1',
        '--env', 'ROS_DOMAIN_ID=' + environment.get('ROS_DOMAIN_ID', '42'),
        '--env', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
        '--env', 'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST',
        '--env', 'CYCLONEDDS_URI=file:///group7_cyclonedds.xml',
        '--mount', f'type=bind,src={cv},dst=/workspace',
        '--mount', f'type=bind,src={tools},dst=/group7_vision_tools,readonly',
        # ZH: 解析 symlink-install 的文件链接，避免容器内链接指向未挂载的宿主路径。
        # EN: Resolve symlink-install files to avoid dangling host paths inside the container.
        '--mount', f'type=bind,src={(share / "launch/vision_inside.launch.py").resolve()},dst=/group7_bringup/vision_inside.launch.py,readonly',
        '--mount', f'type=bind,src={dds},dst=/group7_cyclonedds.xml,readonly',
        options.image, 'bash', '-c', shell, 'group7-vision',
        f'max_fps:={options.max_fps}', f'threads:={options.threads}', f'vision_mode:={vision_mode}',
    ]


def stop_owned(identifier, token, runner=command):
    """ZH: 核对本次唯一标签，绝不停止同名但不属于本次启动的容器。
    EN: Verify the unique label before stopping a container, including name-reuse races.
    """
    result = runner(['docker', 'inspect', '--format',
                     '{{ index .Config.Labels "' + LABEL + '" }}', identifier])
    if result.returncode or result.stdout.strip() != token:
        return False
    stopped = runner(['docker', 'stop', '-t', '20', identifier], timeout=30)
    if stopped.returncode:
        print('ZH: 未确认容器已停止。 EN: Container stop unconfirmed: ' + identifier, flush=True)
    return stopped.returncode == 0


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', required=True)
    parser.add_argument('--share', required=True)
    parser.add_argument('--image', default=os.environ.get('GROUP7_VISION_IMAGE', 'group7-vision-lite:jazzy'))
    parser.add_argument('--container', default=os.environ.get('GROUP7_VISION_CONTAINER', 'group7-vision'))
    parser.add_argument('--max-fps', type=positive_integer, default=3)
    parser.add_argument('--threads', type=positive_integer, default=2)
    parser.add_argument('--vision-mode', choices=('depth', 'mlp'), default='depth')
    options = parser.parse_args(args)
    if os.name != 'posix':
        raise RuntimeError('Run Docker perception inside the Ubuntu VM')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', options.container):
        raise ValueError('Invalid Docker container name')
    require(['docker', 'info', '--format', '{{.ServerVersion}}'],
            'ZH: 检查 Docker 服务和用户权限。 EN: Check Docker service and user permissions.')
    require(['docker', 'image', 'inspect', options.image],
            'ZH: 请先完成现有视觉镜像构建。 EN: Build the existing perception image first.')
    if command(['docker', 'container', 'inspect', options.container]).returncode == 0:
        raise RuntimeError('ZH: 同名视觉容器已存在，请先停止旧视觉。 EN: Stop the existing vision container: '
                           + options.container)
    stopping = False

    def on_signal(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    token = uuid.uuid4().hex
    try:
        with tempfile.TemporaryDirectory(prefix='group7_vision_') as directory:
            cid_file = Path(directory) / 'container.id'
            arguments = build_run(options, os.environ, cid_file, token, vision_mode=options.vision_mode)
            process = subprocess.Popen(arguments, start_new_session=True)
            try:
                while process.poll() is None and not stopping:
                    time.sleep(0.2)
                code = process.poll()
            finally:
                identifier = (cid_file.read_text().strip() if cid_file.is_file() else '') or options.container
                try:
                    stop_owned(identifier, token)
                except (OSError, subprocess.TimeoutExpired) as error:
                    print(f'ZH: 容器清理未确认。 EN: Container cleanup unconfirmed: {error}', flush=True)
                if process.poll() is None:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGTERM)
                        try:
                            process.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid, signal.SIGKILL)
                            process.wait()
            return 0 if stopping else (code if code is not None else 1)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
