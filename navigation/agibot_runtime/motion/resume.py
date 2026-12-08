"""被挡住时"要不要把同一个点再发一次"的判据。

2026-11-02 现场问题：有人挡在路径上，2D 动态障碍层把路堵死，厂家 BT 按
`BtRecovery number_of_retries="5"` 重试完就把任务判失败（state=9）。
人走开之后车不会自己继续，必须手动重新指一次点 —— 因为"任务结束"这个信号
本身就是唯一的终点，nav_hmi 以前只能认命。

这里的问答很简单：**离目标还远、次数没用完、总时间没超** → 值得再发一次。
判据故意做成纯函数（不碰 GDK / 状态），这样现场调参数前可以先单测，
也免得测试要起一台假机器人。
"""
import time

from .. import config


def allowed(dist, tries, blocked_since, now=None):
    """再重发一次还划算吗？

    dist         当前离目标多远（m）；None = 拿不到位姿，别瞎判断
    tries        本轮已经重发过几次
    blocked_since 第一次被挡住的时间戳；None = 还没被挡住过
    now          当前时间（测试注入用）
    """
    if not config.RESUME_ON_BLOCK or dist is None:
        return False
    if dist <= config.RESUME_MIN_DIST or tries >= config.RESUME_MAX_TRIES:
        return False
    if blocked_since is None:
        return True
    now = time.time() if now is None else now
    return now - blocked_since < config.RESUME_BUDGET_S
