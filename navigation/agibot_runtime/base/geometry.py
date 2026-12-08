"""纯几何 / 数值换算。不读任何运行时状态，方便单测。

坐标约定：地图系右手系，x 向右（+X），y 向上（+Y）；航向是弧度，逆时针为正。
"""
import math


def _wrap(a):
    """把角度折到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _clamp(value, limit):
    return max(-limit, min(limit, float(value)))


def _vec3(value):
    if value is None:
        return 0.0, 0.0, 0.0
    return float(value.x), float(value.y), float(value.z)


def _quat_yaw(q):
    """四元数 → 偏航角。

    只用四元数：orientation_euler.z 和它反号，拿来画箭头会转反。
    """
    if q is None:
        return 0.0
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _cell_xy(x, y, grid):
    """地图系米 → 栅格下标。

    平板确认定位时发的是栅格下标，底盘再算 (下标 - 原点格) * 分辨率；
    页面上的 x、y 是米，这里换回去。直接发米会被当成第 0 格附近，差二十多米。
    """
    res = float(grid.resolution)
    if res <= 0:
        raise RuntimeError("栅格分辨率无效")
    return (float(x) - float(grid.origin.position.x)) / res, (float(y) - float(grid.origin.position.y)) / res


def _odom_to_map(x, y, yaw):
    """里程计采样 → 地图系。

    /slam/odom 发的**不是**"车在里程计系里的位姿"，而是"里程计系在车体下的位姿"
    也就是逆变换。三组实测（含 yaw≈π 那组）完全吻合，误差 <5mm：

        curr = R(-yaw)·(-p),   curr_yaw = -yaw
        odom=( 0.656,-0.004,-0.015) → curr=(-0.656,-0.006, 0.015)
        odom=( 0.757,-0.118,-0.024) → curr=(-0.759, 0.100, 0.024)
        odom=( 1.100,-3.177, 0.885) → curr=( 1.765, 2.862,-0.885)

    所以换算就是取逆，不需要任何"学出来"的旋转+平移标定 ——
    以前那套标定只在学它的那个点上成立，车一离开就漂（实测 0.5m 外偏 30cm），
    正是图标乱晃、建图方向全反、保存后跳一下、点位和导航带偏的总根源。
    """
    c, s = math.cos(yaw), math.sin(yaw)
    return (-(c * x + s * y), s * x - c * y, -yaw)
