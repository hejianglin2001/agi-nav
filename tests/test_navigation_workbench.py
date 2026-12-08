"""工作台（8876）走 8001 的那几个口：参数校验、错误形状、动作是否真落到 Adapter。"""

import unittest

from fastapi.testclient import TestClient

from navigation.http_app import create_app
from navigation.service import NavigationService


class _Adapter:
    """只实现工作台用到的那几个方法，其余走 getattr 缺省。"""

    def __init__(self):
        self.calls = []

    def snapshot(self):
        return {"map_id": "202", "stations": [], "ready": False}

    def list_map_names(self):
        return ["201", "202"]

    def current_map_bundle(self):
        return {"stations": [{"station_id": "2", "name": "水壶", "type": 3,
                              "x": 0.0, "y": 0.0, "yaw": 0.0}], "edges": []}

    def map_stations(self, map_name):
        if map_name != "201":
            return None
        return {"id": 201, "name": "201", "points": [
            {"id": 1, "name": "历史点", "type": 0, "x": 1.0, "y": 2.0, "yaw": 0.5},
        ]}

    def work(self, op, body):
        self.calls.append(("work", op, dict(body)))
        if op == "switch":
            raise RuntimeError("底盘拒绝切图")
        return {"slam_state": 1}

    def teleop(self, body):
        self.calls.append(("teleop", body.get("op"), dict(body)))
        if body.get("op") == "disable":
            return {"enabled": False, "chassis_released": False, "warn": "底盘遥控任务没释放"}
        return {"enabled": True}

    def set_nav_mode(self, precision):
        self.calls.append(("mode", bool(precision)))
        return {"precision": bool(precision)}

    def live_png(self):
        return b"\x89PNG-fake"

    def navigation_logs(self, limit=300):
        return {"ok": True, "lines": ["line-%s" % limit]}

    def view_extras(self):
        return {"loc": {"ok": False}, "nav_speed": {"ok": True, "vx": 0.3, "max": 1.0}}


def _service():
    return NavigationService({"adapter": "agibot"}, adapter=_Adapter())


class ServiceWorkTest(unittest.TestCase):
    def setUp(self):
        self.service = _service()

    def test_work_requires_op(self):
        out = self.service.work({})
        self.assertFalse(out["ok"])
        self.assertIn("op is required", out["message"])

    def test_work_rejects_goto_so_only_goto_endpoint_moves_the_robot(self):
        out = self.service.work({"op": "goto", "map_id": "202", "point_id": "2"})
        self.assertFalse(out["ok"])
        self.assertIn("unsupported op", out["message"])
        self.assertEqual(self.service.adapter.calls, [])

    def test_work_forwards_and_returns_action_result(self):
        out = self.service.work({"op": "point", "map_id": "202", "x": 1.0, "y": 2.0})
        self.assertTrue(out["ok"])
        self.assertEqual(out["slam_state"], 1)
        self.assertEqual(out["result"], {"slam_state": 1})
        self.assertEqual(self.service.adapter.calls[0][1], "point")

    def test_work_turns_vendor_error_into_message(self):
        out = self.service.work({"op": "switch", "map_id": "201"})
        self.assertFalse(out["ok"])
        self.assertEqual(out["message"], "底盘拒绝切图")

    def test_work_rejects_precision_ops(self):
        # 8001 只做普通图；高精度动作要给明确理由，不能当成 op 打错。
        for op in ("hd_scan", "hd_relocalize", "hd_mapping", "reloc_hd"):
            out = self.service.work({"op": op})
            self.assertFalse(out["ok"], op)
            self.assertIn("高精度", out["message"], op)
        self.assertEqual(self.service.adapter.calls, [])

    def test_work_rejects_hd_point_so_it_cannot_land_in_the_hd_library(self):
        # 两套点位库 id 会重号：hd=true 放过去，点会写进高精度库、普通图上找不到。
        out = self.service.work({"op": "point", "map_id": "202", "hd": True, "x": 1})
        self.assertFalse(out["ok"])
        self.assertIn("hd", out["message"])
        self.assertEqual(self.service.adapter.calls, [])


class ServiceTeleopTest(unittest.TestCase):
    def setUp(self):
        self.service = _service()

    def test_teleop_rejects_unknown_op(self):
        out = self.service.teleop({"op": "fly"})
        self.assertFalse(out["ok"])
        self.assertIn("enable, twist, stop or disable", out["message"])

    def test_teleop_twist_coerces_numbers(self):
        self.service.teleop({"op": "twist", "vx": "0.2", "wz": "0"})
        body = self.service.adapter.calls[0][2]
        self.assertEqual(body["vx"], 0.2)
        self.assertEqual(body["wz"], 0.0)

    def test_teleop_twist_rejects_non_number(self):
        out = self.service.teleop({"op": "twist", "vx": "快一点"})
        self.assertFalse(out["ok"])
        self.assertEqual(self.service.adapter.calls, [])

    def test_disable_reports_unreleased_chassis(self):
        out = self.service.teleop({"op": "disable"})
        self.assertTrue(out["ok"])
        self.assertIs(out["chassis_released"], False)
        self.assertEqual(out["message"], "底盘遥控任务没释放")


class ServiceModeTest(unittest.TestCase):
    def test_mode_maps_to_vendor_flag(self):
        service = _service()
        out = service.mode({"mode": "precision"})
        self.assertTrue(out["accepted"])
        self.assertEqual(service.adapter.calls, [("mode", True)])

    def test_mode_rejects_unknown(self):
        out = _service().mode({"mode": "turbo"})
        self.assertFalse(out["ok"])


class MapDetailHistoryTest(unittest.TestCase):
    def test_history_map_returns_its_own_stations(self):
        body = _service().map_detail("201")
        self.assertIsNotNone(body)
        self.assertEqual(len(body["stations"]), 1)
        self.assertEqual(body["stations"][0]["name"], "历史点")

    def test_current_map_keeps_chassis_stations_with_type(self):
        body = _service().map_detail("202")
        self.assertEqual(body["stations"][0]["type"], 3)


class RoutesTest(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(create_app(_service()))

    def test_post_work(self):
        out = self.client.post("/navigation/work", json={"op": "point", "x": 1}).json()
        self.assertTrue(out["ok"])

    def test_post_teleop(self):
        out = self.client.post("/navigation/teleop", json={"op": "enable"}).json()
        self.assertTrue(out["enabled"])

    def test_post_mode(self):
        out = self.client.post("/navigation/mode", json={"mode": "normal"}).json()
        self.assertEqual(out["mode"], "normal")

    def test_live_image_returns_png(self):
        resp = self.client.get("/navigation/live/image")
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.headers["content-type"], "image/png")

    def test_logs_returns_lines(self):
        out = self.client.get("/navigation/logs?limit=50").json()
        self.assertEqual(out, {"ok": True, "lines": ["line-50"]})

    def test_view_carries_workbench_readings(self):
        body = self.client.get("/navigation/view").json()
        self.assertEqual(body["navigation"]["nav_speed"]["vx"], 0.3)


class LiveImageEmptyTest(unittest.TestCase):
    def test_no_frame_is_204(self):
        class _Empty(_Adapter):
            def live_png(self):
                return None

        service = NavigationService({"adapter": "agibot"}, adapter=_Empty())
        resp = TestClient(create_app(service)).get("/navigation/live/image")
        self.assertEqual(resp.status_code, 204)


if __name__ == "__main__":
    unittest.main()
