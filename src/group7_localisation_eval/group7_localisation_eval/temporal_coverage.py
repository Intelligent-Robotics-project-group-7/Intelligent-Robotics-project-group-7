"""ZH: 用样本支持的时间区间衡量覆盖率，避免固定分箱边界抖动。
EN: Measure coverage by sample-supported time intervals, avoiding fixed-bin boundary jitter.
"""
import math

VERSION='paired_interval_union_v2'


def supported_coverage(stamps,start,end,period):
    """ZH: 每个有效配对仅支持一个标称采样周期，合并区间；不跨长缺口填充。
    EN: Each valid pair supports one nominal sampling period; merge intervals without filling long gaps.
    """
    if end<=start or period<=0:raise ValueError('Positive interval and sampling period required')
    intervals=[]
    for t in sorted(set(float(v) for v in stamps if math.isfinite(v))):
        if start<=t<=end:intervals.append((max(start,t-period/2),min(end,t+period/2)))
    total=0.;right=start
    for left,stop in intervals:
        total+=max(0.,stop-max(left,right));right=max(right,stop)
    return min(1.,max(0.,total/(end-start)))
