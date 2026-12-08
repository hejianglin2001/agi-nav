"""智元「保存地图」：/maps/save 走适配器写底盘 GDK 库。

点位在底盘库里，整表 `UpdateMapInfo` 写回。
这里锁住接口这一层的行为：换新快照编号、幂等、只改不增删、失败给明确错误码。
"""
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

for _name in ("hmi_msgs_pb", "hmi_msgs_pb.hmi_map_pb2"):
    if _name not in sys.modules:
        try:
            __import__(_name)
        except ImportError:
            sys.modules[_name] = types.ModuleType(_name)

from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.map import points
from navigation.service import NavigationService, snapshot_id


class _SaveAdapter:
    """像智元：站点 id 就是点位 id，save_map 直接写底盘。"""

    fms_map_packages = False

    def __init__(self, map_name="187", stations=None, fail=None):
        self.map_name = map_name
        self.saved = []
        self.fail = fail
        self.stations = stations if stations is not None else [
            {"station_id": "1", "name": "1", "vendor_id": "1", "x": 0.0, "y": 0.07, "yaw": 0.0},
            {"station_id": "2", "name": "2", "vendor_id": "2", "x": 0.39, "y": 0.49, "yaw": 1.48},
        ]

    def snapshot(self):
        return {"map_id": self.map_name, "ready": True, "stations": list(self.stations)}

    def chassis_status(self):
        return {"ready": True, "map_name": self.map_name,
                "position": {"x": 0.0, "y": 0.0, "yaw": 0.0}}

    def current_map_bundle(self):
        return {"stations": list(self.stations), "edges": []}

    def list_map_names(self):
        return [self.map_name]

    def refresh_stations(self, **_kw):
        return {"accepted": True, "map_id": self.map_name}

    def save_map(self, map_name, stations):
        if self.fail is not None:
            return self.fail
        self.saved.append((map_name, stations))
        return {"accepted": True, "map_id": map_name, "updated": [2]}


def _service(adapter):
    return NavigationService(
        {"adapter": "agibot", "maps_dir": tempfile.mkdtemp(), "agibot": {}},
        adapter=adapter,
    )


class AgibotSaveMapTest(unittest.TestCase):
    def test_save_writes_chassis_and_returns_new_snapshot(self) -> None:
        adapter = _SaveAdapter()
        service = _service(adapter)
        body = {
            "request_id": "save-1",
            "map_id": snapshot_id("187"),
            "stations": [{"station_id": "2", "x": 0.5, "y": 0.6, "yaw": 1.57}],
            "roles": [{"role_id": "charging-1", "role_type": "charging", "station_id": "2"}],
            "routes": [],
        }
        out = service.save_map(body)
        self.assertTrue(out["accepted"], out)
        self.assertEqual(out["state"], "SUCCEEDED")
        self.assertEqual(adapter.saved[0][0], "187")
        self.assertEqual(adapter.saved[0][1][0]["x"], 0.5)
        new_id = out["result"]["map_id"]
        self.assertNotEqual(new_id, body["map_id"])
        # 幂等：同一个 request_id 再来一次不再写底盘。
        again = service.save_map(body)
        self.assertEqual(again["result"]["map_id"], new_id)
        self.assertEqual(len(adapter.saved), 1)
        # 换参数复用 request_id 要拒。
        conflict = dict(body, stations=[{"station_id": "2", "x": 0.9, "y": 0.6, "yaw": 0.0}])
        self.assertEqual(service.save_map(conflict)["error_code"], "NAVIGATION_INVALID_REQUEST")
        # 保存后编号跟着换，角色路线能在详情里查到。
        self.assertEqual(service.maps_catalog()["current_map_id"], new_id)
        self.assertEqual(service.map_detail(new_id)["roles"][0]["role_id"], "charging-1")
        self.assertEqual(service.status_of("save-1")["result"]["map_id"], new_id)

    def test_save_rejects_unknown_map(self) -> None:
        adapter = _SaveAdapter()
        service = _service(adapter)
        body = {"request_id": "save-2", "map_id": "not-a-snapshot",
                "stations": [{"station_id": "2", "x": 0.0, "y": 0.0, "yaw": 0.0}],
                "roles": [], "routes": []}
        self.assertEqual(service.save_map(body)["error_code"], "NAVIGATION_UNKNOWN_MAP")
        self.assertEqual(adapter.saved, [])

    def test_chassis_failure_is_surfaced(self) -> None:
        adapter = _SaveAdapter(fail={"accepted": False,
                                     "error_code": "NAVIGATION_INVALID_REQUEST",
                                     "message": "station 9 is not on map 187"})
        service = _service(adapter)
        out = service.save_map({"request_id": "save-3", "map_id": snapshot_id("187"),
                                "stations": [{"station_id": "9", "x": 0.0, "y": 0.0, "yaw": 0.0}],
                                "roles": [], "routes": []})
        self.assertFalse(out["accepted"])
        self.assertEqual(out["error_code"], "NAVIGATION_INVALID_REQUEST")
        self.assertIn("not on map", out["message"])

    def test_adapter_without_native_save_still_needs_fms(self) -> None:
        """没有原生 save_map 的适配器按「这份构建没有地图包」拒绝。"""

        class _NoSave(_SaveAdapter):
            save_map = None

        service = _service(_NoSave())
        out = service.save_map({"request_id": "save-4", "map_id": snapshot_id("187"),
                                "stations": [{"station_id": "2", "x": 0.0, "y": 0.0, "yaw": 0.0}],
                                "roles": [], "routes": []})
        self.assertEqual(out["error_code"], "NAVIGATION_UNAVAILABLE")


class _FakePose:
    def __init__(self):
        self.position = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.orientation = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)


class _FakePt:
    def __init__(self):
        self.header = types.SimpleNamespace(frame_id="")
        self.pose = _FakePose()


class _FakeGuide:
    def __init__(self, pid, x, y, yaw=0.0):
        import math

        self.id = pid
        self.type = 0
        self.name = str(pid)
        self.pt = _FakePt()
        self.pt.pose.position.x = x
        self.pt.pose.position.y = y
        self.pt.pose.orientation.z = math.sin(yaw / 2.0)
        self.pt.pose.orientation.w = math.cos(yaw / 2.0)


class _FakeMsg:
    def __init__(self, guides):
        self.id = 187
        self.guide_pts = guides


class _FakePub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class UpdatePointPosesTest(unittest.TestCase):
    def setUp(self):
        self._frames = dict(state._point_frames)
        state._point_frames.clear()

    def tearDown(self):
        state._point_frames.clear()
        state._point_frames.update(self._frames)

    def test_publishes_new_pose_and_marks_page(self) -> None:
        pub = _FakePub()
        msg = _FakeMsg([_FakeGuide(1, 0.0, 0.07), _FakeGuide(2, 0.39, 0.49, 1.48)])
        with patch.object(state, "_map_pub", pub), patch.object(points, "_stored_update", return_value=msg):
            out = points._update_point_poses(187, [{"id": 2, "x": 0.5, "y": 0.6, "yaw": 1.57}])
        self.assertEqual(out["updated"], [2])
        self.assertEqual(len(pub.sent), 1)
        point = pub.sent[0].guide_pts[1]
        self.assertAlmostEqual(point.pt.pose.position.x, 0.5)
        self.assertAlmostEqual(point.pt.pose.position.y, 0.6)
        self.assertEqual(point.pt.header.frame_id, "map")
        # 点 1 没动，名字还在。
        self.assertAlmostEqual(pub.sent[0].guide_pts[0].pt.pose.position.y, 0.07)
        self.assertEqual(pub.sent[0].guide_pts[0].name, "1")
        self.assertEqual(state._point_frames["187:2"], "page")

    def test_unknown_point_is_an_error(self) -> None:
        pub = _FakePub()
        msg = _FakeMsg([_FakeGuide(1, 0.0, 0.0)])
        with patch.object(state, "_map_pub", pub), patch.object(points, "_stored_update", return_value=msg):
            with self.assertRaises(RuntimeError):
                points._update_point_poses(187, [{"id": 9, "x": 0.0, "y": 0.0, "yaw": 0.0}])
        self.assertEqual(pub.sent, [])


if __name__ == "__main__":
    unittest.main()
