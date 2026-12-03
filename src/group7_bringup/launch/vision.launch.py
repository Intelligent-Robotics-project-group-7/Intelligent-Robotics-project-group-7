"""ZH: 启动 Docker 视觉和自动目标交接。 EN: Start Docker perception and automatic target handoff."""
from group7_bringup.launch_support import description


def generate_launch_description():
    return description('vision')
