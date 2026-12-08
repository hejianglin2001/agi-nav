"""智元适配器的建图代理 + 纯翻译逻辑测试。

这里不碰 GDK：runtime 用假对象注入，service 用带 `drawing_blocking` 标记的
假适配器。目的是锁住两件事：
  1. 智元走 `_drawing_delegate`，不靠底盘状态码轮询；
  2. 新图编号由底盘分配时，nav 的接口形状（session_id / map_id）不变。
"""
import tempfile
import types
import unittest
from unittest.mock import patch

from navigation.adapters.agibot import AgibotNavigationAdapter
from navigation.service import NavigationService


class _FakeRuntime:
    def __init__(self) -> None:
        self.state = types.SimpleNamespace(_slam=types.SimpleNamespace(cancel_mapping=lambda: None))

    def call(self, fn):
        return fn()

    def error(self) -> str:
        return ""


class _BlockingDrawAdapter:
    """模拟智元：没有 sys_state，保存后当前图换成底盘分配的新编号。"""

    drawing_blocking = True

    def __init__(self) -> None:
        self.map_name = "7"
        self.saved = "8"
        self.ready = True
        self.position = {"x": 1.0, "y": 2.0, "yaw": 0.3}
        self.calls = []
        self.cleared = 0
        self.refreshed = 0
        self.switches = []
        self.stuck = False

    def snapshot(self):
        return {"map_id": self.map_name, "ready": self.ready, "stations": []}

    def chassis_status(self):
        return {"ready": self.ready, "map_name": self.map_name, "position": dict(self.position)}

    def draw_map(self, action, map_name=""):
        self.calls.append((action, map_name))
        if action == "finish" and not self.stuck:
            self.map_name = self.saved
        return {"accepted": True}

    def refresh_stations(self, pull_occupancy=False, adopt_map=False):
        self.refreshed += 1
        return {"accepted": True, "map_id": self.map_name}

    def clear_mapping(self):
        self.cleared += 1

    def switch_map(self, map_name, x_m, y_m, yaw, force_pose=False):
        self.switches.append((map_name, x_m, y_m, yaw, force_pose))
        self.map_name = map_name
        return {"accepted": True}


class BlockingDrawingTest(unittest.TestCase):
    def _service(self, adapter, **agibot):
        cfg = {"adapter": "agibot", "maps_dir": tempfile.mkdtemp(), "agibot": agibot}
        return NavigationService(cfg, adapter=adapter)

    def test_start_finish_reports_chassis_map_id(self) -> None:
        adapter = _BlockingDrawAdapter()
        service = self._service(adapter, drawing_timeout_sec=1)
        started = service.drawing_start({"request_id": "d-start-1", "map_name": "暂定名"})
        self.assertTrue(started["accepted"])
        session_id = started["session_id"]
        self.assertEqual(started["result"]["state"], "collecting")
        self.assertEqual(adapter.calls, [("start", "暂定名")])

        # 同一 session 只开一次；重复 start 是 RESOURCE_BUSY。
        busy = service.drawing_start({"request_id": "d-start-2", "map_name": "暂定名"})
        self.assertEqual(busy["error_code"], "RESOURCE_BUSY")

        finished = service.drawing_finish(
            {"request_id": "d-finish-1", "session_id": session_id, "map_name": "暂定名"}
        )
        self.assertTrue(finished["accepted"])
        # 智元的真实图号来自底盘，不是调用方给的名字。
        self.assertEqual(finished["result"]["map_id"], "8")
        self.assertEqual(adapter.calls[-1], ("finish", "暂定名"))
        self.assertGreaterEqual(adapter.refreshed, 1)
        self.assertEqual(service.drawing_preview(session_id)["map_id"], "8")
        self.assertEqual(service.drawing_preview(session_id)["state"], "saved")

        # 同 request_id 同参数重放，结果一致。
        again = service.drawing_finish(
            {"request_id": "d-finish-1", "session_id": session_id, "map_name": "暂定名"}
        )
        self.assertEqual(again["result"]["map_id"], "8")

    def test_cancel_clears_half_built_grid(self) -> None:
        adapter = _BlockingDrawAdapter()
        service = self._service(adapter)
        started = service.drawing_start({"request_id": "d-start-3", "map_name": "hall"})
        cancelled = service.drawing_cancel(
            {"request_id": "d-cancel-1", "session_id": started["session_id"]}
        )
        self.assertTrue(cancelled["accepted"])
        self.assertEqual(cancelled["result"]["state"], "cancelled")
        self.assertEqual(adapter.cleared, 1)
        self.assertEqual(adapter.calls[-1], ("cancel", ""))
        self.assertEqual(service.drawing_preview(started["session_id"])["state"], "cancelled")

    def test_finish_without_new_map_releases_and_restores(self) -> None:
        adapter = _BlockingDrawAdapter()
        adapter.stuck = True
        service = self._service(adapter, drawing_timeout_sec=0.2)
        started = service.drawing_start({"request_id": "d-start-4", "map_name": "hall"})
        finished = service.drawing_finish(
            {"request_id": "d-finish-4", "session_id": started["session_id"], "map_name": "hall"}
        )
        self.assertFalse(finished["accepted"])
        self.assertEqual(finished["error_code"], "NAVIGATION_NOT_READY")
        # 建图前那张图的位姿被用来切回去。
        self.assertEqual(adapter.switches[0][0], "7")
        # 会话不能一直占着，下一次还能开。
        again = service.drawing_start({"request_id": "d-start-5", "map_name": "hall"})
        self.assertTrue(again["accepted"])

    def test_finish_rejects_unknown_session(self) -> None:
        service = self._service(_BlockingDrawAdapter())
        missing = service.drawing_finish(
            {"request_id": "d-finish-6", "session_id": "nope", "map_name": "hall"}
        )
        self.assertEqual(missing["error_code"], "NAVIGATION_INVALID_REQUEST")


class _RawIdAdapter:
    """像智元：/state 的 map_id 就是底盘编号本身，不是快照 UUID。"""

    fms_map_packages = False

    def __init__(self) -> None:
        self.map_name = "3"
        self.deleted = []
        self.switches = []

    def snapshot(self):
        return {"map_id": self.map_name, "ready": True, "stations": []}

    def list_map_names(self):
        return ["2", "3"]

    def chassis_status(self):
        return {"ready": True, "map_name": self.map_name,
                "position": {"x": 0.0, "y": 0.0, "yaw": 0.0}}

    def delete_map(self, name):
        self.deleted.append(name)
        return {"accepted": True}

    def switch_map(self, name, x, y, yaw, force_pose=False):
        self.switches.append((name, x, y, yaw, force_pose))
        self.map_name = name
        return {"accepted": True}

    def refresh_stations(self, **_kw):
        return {"accepted": True, "map_id": self.map_name}


class RawMapIdTest(unittest.TestCase):
    def test_delete_accepts_chassis_map_id(self) -> None:
        adapter = _RawIdAdapter()
        service = NavigationService(
            {"adapter": "agibot", "maps_dir": tempfile.mkdtemp(), "agibot": {}},
            adapter=adapter,
        )
        out = service.delete_map("2", {"request_id": "del-raw-1"})
        self.assertTrue(out["accepted"], out)
        self.assertEqual(adapter.deleted, ["2"])
        # 当前图不能删。
        busy = service.delete_map("3", {"request_id": "del-raw-2"})
        self.assertEqual(busy["error_code"], "MAP_IN_USE")

    def test_delete_does_not_need_an_external_map_service(self) -> None:
        adapter = _RawIdAdapter()
        service = NavigationService(
            {
                "adapter": "agibot",
                "maps_dir": tempfile.mkdtemp(),
                "agibot": {},
            },
            adapter=adapter,
        )
        out = service.delete_map("2", {"request_id": "del-raw-3"})
        self.assertTrue(out["accepted"], out)
        self.assertEqual(adapter.deleted, ["2"])

    def test_switch_accepts_chassis_map_id(self) -> None:
        adapter = _RawIdAdapter()
        service = NavigationService(
            {"adapter": "agibot", "maps_dir": tempfile.mkdtemp(), "agibot": {}},
            adapter=adapter,
        )
        out = service.switch_map({
            "request_id": "sw-raw-1",
            "map_id": "2",
            "initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5},
        })
        self.assertTrue(out["accepted"], out)
        self.assertEqual(adapter.switches[0][0], "2")
        self.assertEqual(adapter.map_name, "2")


class AgibotAdapterTest(unittest.TestCase):
    def test_declares_blocking_drawing(self) -> None:
        self.assertIs(AgibotNavigationAdapter.drawing_blocking, True)

    def test_fms_packages_are_rejected(self) -> None:
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=_FakeRuntime())
        service = NavigationService(
            {
                "adapter": "agibot",
                "maps_dir": tempfile.mkdtemp(),
            },
            adapter=adapter,
        )
        for name, body in (
            ("export_map", {"request_id": "x-1", "map_id": "187"}),
            ("upload_map", {"request_id": "x-2"}),
            ("import_map", {"request_id": "x-4", "map_name": "m-1", "topology": {}}),
        ):
            out = getattr(service, name)(body)
            self.assertFalse(out["accepted"], name)
            self.assertEqual(out["error_code"], "NAVIGATION_UNAVAILABLE", name)
            self.assertIn("MATRIX/FMS", out["message"], name)

    def test_save_map_is_native_but_not_fms(self) -> None:
        """保存地图是适配器自己写底盘，不是 FMS 包；但这里没有 GDK，所以要报厂家错误。"""
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=_FakeRuntime())
        service = NavigationService(
            {
                "adapter": "agibot",
                "maps_dir": tempfile.mkdtemp(),
            },
            adapter=adapter,
        )
        out = service.save_map({"request_id": "x-3", "map_id": "187",
                                "stations": [], "roles": [], "routes": []})
        self.assertFalse(out["accepted"])
        self.assertNotEqual(out["error_code"], "NAVIGATION_UNAVAILABLE")
        self.assertNotIn("MATRIX/FMS", out["message"])

    def test_draw_map_dispatches_vendor_actions(self) -> None:
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=_FakeRuntime())
        seen = []
        with patch("navigation.agibot_runtime.map.mapping._mapping",
                   side_effect=lambda op: seen.append(op) or {"slam_state": 1}):
            for action in ("start", "finish", "cancel"):
                out = adapter.draw_map(action)
                self.assertTrue(out["accepted"], action)
            bad = adapter.draw_map("bogus")
        # nav 的 finish 必须翻成底层的 save：直传 finish 会命中"未知建图操作"，
        # 会话停在采集中（现场用合法会话调 /maps/drawing/finish 复现过）。
        self.assertEqual(seen, ["start", "save", "cancel"])
        self.assertFalse(bad["accepted"])
        self.assertEqual(bad["error_code"], "NAVIGATION_INVALID_REQUEST")

    def test_station_resolution_accepts_id_and_name(self) -> None:
        # 智元的约定：station_id 是点位数字 id 的字符串，点位名同时当别名。
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=_FakeRuntime())
        table = {
            "mode": "normal",
            "map_id": "3",
            "stations": [
                {"station_id": "11", "name": "A点", "x": 0.0, "y": 0.0, "yaw": 0.0},
                {"station_id": "12", "name": "B点", "x": 1.0, "y": 0.0, "yaw": 0.0},
            ],
        }
        self.assertEqual(adapter._resolve_station("11", table)[0], 11)
        self.assertEqual(adapter._resolve_station("b点", table)[0], 12)
        point, message = adapter._resolve_station("不存在", table)
        self.assertIsNone(point)
        self.assertIn("不存在", message)

    def test_clear_mapping_uses_slam_cancel(self) -> None:
        calls = []
        runtime = _FakeRuntime()
        runtime.state._slam = types.SimpleNamespace(cancel_mapping=lambda: calls.append("cancel"))
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=runtime)
        adapter.clear_mapping()
        self.assertEqual(calls, ["cancel"])


class _SaveWaitRuntime:
    """只带主锁 + slam 状态的最小 runtime，用来验保存等待逻辑。"""

    def __init__(self, states) -> None:
        import threading

        self.state = types.SimpleNamespace(
            _lock=threading.Lock(),
            _slam=types.SimpleNamespace(get_slam_state=lambda: states.pop(0)),
        )

    def call(self, fn):
        with self.state._lock:
            return fn()

    def call_teleop(self, fn):
        return fn()

    def error(self) -> str:
        return ""


class MappingSaveWaitTest(unittest.TestCase):
    """建图保存必须等 slam_state 归 0 才算存完，否则调用方只能再点一次。"""

    def test_save_waits_until_slam_state_is_zero(self) -> None:
        runtime = _SaveWaitRuntime([1, 1, 0])
        adapter = AgibotNavigationAdapter({"adapter": "agibot"}, runtime=runtime)
        with patch("navigation.agibot_runtime.map.mapping._mapping",
                   return_value={"slam_state": 1}), \
             patch("navigation.agibot_runtime.pose.frames.slam_state_now",
                   side_effect=lambda: runtime.state._slam.get_slam_state()), \
             patch.object(AgibotNavigationAdapter, "refresh_stations",
                          return_value={"accepted": True}):
            out = adapter.work("mapping", {"action": "save"})
        self.assertEqual(out["slam_state"], 0)
        self.assertNotIn("warn", out)


if __name__ == "__main__":
    unittest.main()
