"""取不到里程计时的解释：说清"没定上位"，并把底盘报的原因带出来。

真事故：现场看到 `GetOdomInfo failed` 以为是传感器/线路坏了，往 ROS 上查了半天。
实际是底盘处于受限状态（LIMITED）不出定位里程计。
"""
import types
import unittest
from unittest.mock import patch

from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.base.state import _live
from navigation.agibot_runtime.pose import frames


class OdomFailHintTest(unittest.TestCase):
    def test_mentions_restricted_state_when_chassis_says_nothing(self):
        hint = frames._odom_fail_hint("GetOdomInfo failed", {"control_mode": 1})
        self.assertIn("没定上位", hint)
        self.assertIn("受限", hint)
        self.assertNotIn("GetOdomInfo failed", hint)

    def test_surfaces_chassis_error_message(self):
        hint = frames._odom_fail_hint(
            "GetOdomInfo failed",
            {"control_mode": 2, "error_code": 7, "error_msg": "please check power mode"},
        )
        self.assertIn("please check power mode", hint)

    def test_ignores_unrelated_errors(self):
        self.assertEqual(frames._odom_fail_hint("socket timeout", {}), "")


class LocCarriesChassisReasonTest(unittest.TestCase):
    def setUp(self):
        self._saved_robot = state._robot
        self._saved_slam = state._slam
        self._saved_gate = dict(frames._pull_gate)
        self._saved_odom = _live.get("odom")
        frames._restrict_probe.update(at=0.0, value={})
        frames._pull_gate.update(at=0.0, fail_at=0.0, err="")

    def tearDown(self):
        state._robot = self._saved_robot
        state._slam = self._saved_slam
        frames._restrict_probe.update(at=0.0, value={})
        frames._pull_gate.update(self._saved_gate)
        if self._saved_odom is None:
            _live.pop("odom", None)
        else:
            _live["odom"] = self._saved_odom

    def test_loc_reports_why_when_odom_is_missing(self):
        state._robot = types.SimpleNamespace(
            get_motion_control_status=lambda: types.SimpleNamespace(
                control_mode=2, error_code=7, error_msg="please check power mode"
            )
        )
        state._slam = types.SimpleNamespace(
            get_odom_info=lambda: (_ for _ in ()).throw(RuntimeError("GetOdomInfo failed"))
        )
        with patch.object(frames, "_fresh_odom", return_value=None):
            out = frames._loc()
        self.assertFalse(out["ok"])
        self.assertEqual(out["error"], "GetOdomInfo failed")   # 原文保留
        self.assertEqual(out["chassis"]["error_msg"], "please check power mode")
        self.assertIn("please check power mode", out["hint"])

    def test_failed_odom_is_not_asked_again_inside_the_backoff(self):
        calls = []

        def boom():
            calls.append(1)
            raise RuntimeError("GetOdomInfo failed")

        state._robot = types.SimpleNamespace(
            get_motion_control_status=lambda: types.SimpleNamespace(
                control_mode=1, error_code=0, error_msg=""
            )
        )
        state._slam = types.SimpleNamespace(get_odom_info=boom)
        _live.pop("odom", None)
        first = frames._loc()
        second = frames._loc()
        self.assertFalse(first["ok"])
        self.assertFalse(second["ok"])
        self.assertEqual(second["error"], "GetOdomInfo failed")
        self.assertEqual(len(calls), 1, "退避窗口内不该再问一次 get_odom_info")

    def test_probe_is_throttled(self):
        calls = []
        state._robot = types.SimpleNamespace(
            get_motion_control_status=lambda: calls.append(1) or types.SimpleNamespace(
                control_mode=1, error_code=0, error_msg=""
            )
        )
        frames._chassis_restrict()
        frames._chassis_restrict()
        frames._chassis_restrict()
        self.assertEqual(len(calls), 1, "10s 内只该问一次 GDK")


if __name__ == "__main__":
    unittest.main()
