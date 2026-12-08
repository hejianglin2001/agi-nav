"""智元点位坐标系判定的回归测试。

现场踩过的坑：部署换成 nav 之后 `runtime/agibot/points_frame.json` 没搬过来，
187 的点 2 又恰好"原值"和"翻过去"都落在空地，旧逻辑就默认当成 odom 换算，
结果目标点被镜像到原点另一侧，发出去偏了 1m，看着像"图串了"。
这里锁住：分不出来时按 page（原值直出），只有确实更闲才判 odom；
另外锁一下 nav_hmi → nav 的状态文件一次性迁移。
"""
import json
import math
import os
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

# 开发机上没有厂家发的 protobuf 桩（hmi_msgs_pb 是随 GDK 一起装的），
# 这里只为"能 import 到这个模块"占个位；被测逻辑一处都不用这些消息类型。
for _name in ("hmi_msgs_pb", "hmi_msgs_pb.hmi_map_pb2"):
    if _name not in sys.modules:
        try:
            __import__(_name)
        except ImportError:
            sys.modules[_name] = types.ModuleType(_name)

from navigation.agibot_runtime import config
from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.map import points


def _guide(pid=2, x=0.391, y=0.492, yaw=1.4818):
    half = yaw / 2.0
    return types.SimpleNamespace(
        id=pid,
        pt=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y, z=0.0),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
        ),
    )


class PointFrameTest(unittest.TestCase):
    def setUp(self):
        self._saved = dict(state._point_frames)
        state._point_frames.clear()

    def tearDown(self):
        state._point_frames.clear()
        state._point_frames.update(self._saved)

    def test_ambiguous_guess_keeps_raw_value(self):
        """两种解释都落在空地 → 按 page，不要把点镜像过去。"""
        with patch.object(points, "_free_score", return_value=2):
            self.assertEqual(points._point_frame(187, _guide()), "page")
            x, y, yaw = points._stored_xy(187, _guide())
            self.assertAlmostEqual(x, 0.391, places=3)
            self.assertAlmostEqual(y, 0.492, places=3)
            self.assertAlmostEqual(yaw, 1.4818, places=3)

    def test_marked_odom_is_converted(self):
        state._point_frames["187:2"] = "odom"
        x, y, _yaw = points._stored_xy(187, _guide())
        self.assertAlmostEqual(x, -0.5246, places=3)
        self.assertAlmostEqual(y, 0.3448, delta=0.002)

    def test_guess_odom_only_when_flip_is_clearer(self):
        """原值落在障碍、翻过去才是空地 → 这才是旧版 odom 点。"""
        def score(_map_id, x, _y):
            return 2 if x < 0 else 0
        with patch.object(points, "_free_score", side_effect=score):
            self.assertEqual(points._point_frame(187, _guide()), "odom")


class LegacyStateMigrationTest(unittest.TestCase):
    def test_copies_missing_and_keeps_existing(self):
        with tempfile.TemporaryDirectory() as legacy, tempfile.TemporaryDirectory() as dest:
            with open(os.path.join(legacy, "points_frame.json"), "w") as handle:
                json.dump({"187:2": "page"}, handle)
            target = os.path.join(dest, "points_frame.json")
            with patch.object(config, "LEGACY_STATE_DIR", legacy), \
                    patch.object(config, "POINTS_FRAME_FILE", target):
                config._migrate_legacy_state()
                self.assertEqual(json.load(open(target)), {"187:2": "page"})

                with open(target, "w") as handle:
                    json.dump({"187:2": "odom"}, handle)
                config._migrate_legacy_state()
                self.assertEqual(json.load(open(target)), {"187:2": "odom"})

    def test_no_legacy_dir_is_a_noop(self):
        with patch.object(config, "LEGACY_STATE_DIR", "/nonexistent/nav_hmi"):
            config._migrate_legacy_state()


if __name__ == "__main__":
    unittest.main()
