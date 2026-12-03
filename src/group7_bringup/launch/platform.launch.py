"""ZH: 启动仿真、传感器、SLAM 和 Nav2。 EN: Start simulation, sensors, SLAM and Nav2."""
from group7_bringup.launch_support import description


def generate_launch_description():
    return description('platform')
