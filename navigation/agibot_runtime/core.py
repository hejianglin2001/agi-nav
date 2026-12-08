"""兼容聚合层：把各模块的名字收在一起。

`session.py`、老脚本、调试用的 `core._pose` 都从这里取。
真正的实现按域拆在 navhmi/ 下的各个模块里，这里不放业务逻辑。
"""
from . import api, config, runtime
from .base import geometry, pngcodec, state, trace
from .map import mapping, maps, points
from .motion import avoid, chassis, navigation, tuning
from .pose import frames, hdslam, localize

# 聚合顺序即优先级：后面的覆盖前面的（api 是最终对外层）
_MODULES = (
    config,
    state,
    geometry,
    pngcodec,
    trace,
    tuning,
    frames,
    hdslam,
    points,
    maps,
    localize,
    avoid,
    chassis,
    mapping,
    navigation,
    runtime,
    api,
)


def _absorb():
    for module in _MODULES:
        for name, value in vars(module).items():
            if name.startswith("__"):
                continue
            globals()[name] = value


_absorb()
