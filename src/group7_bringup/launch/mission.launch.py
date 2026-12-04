"""ZH: 数据就绪后启动告警搜寻任务。 EN: Start the alert/search mission after inputs are ready."""
from group7_bringup.launch_support import description


def generate_launch_description():
    return description('mission')
