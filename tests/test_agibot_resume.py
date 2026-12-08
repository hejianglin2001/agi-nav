"""启动续定位：不能因为"取不到里程计"就不发重定位。

这条是现场事故直接换来的（2026-11-27）：底盘没定上位时不发布定位里程计，
而续定位的前置检查是 `loc()`——`loc()` 又依赖那个里程计。于是
「没定位 → 不发重定位 → 永远没定位」，11:18~11:50 一直卡着，人手点一次立刻好。

这里锁住三件事：
  1. 没里程计也要把请求发出去；
  2. 发了没收敛要重发，不能一次就判死；
  3. 重发够次数才明确让人手动点。
"""
import time
import types
import unittest
from unittest.mock import patch

from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.pose import hdslam

LAST_POSE = (0.657, -1.242, 0.015, 202)


class ResumeMapLocalizationTest(unittest.TestCase):
    def setUp(self):
        self._saved_resume = dict(state._hd_resume)
        self._saved_maps = state._maps
        state._hd_resume.clear()
        state._hd_resume.update(done=False, at=0.0, sent_at=0.0, tries=0, note="")
        state._maps = types.SimpleNamespace(
            get_curr_map=lambda: types.SimpleNamespace(id=202)
        )
        self.reloc = []

    def tearDown(self):
        state._hd_resume.clear()
        state._hd_resume.update(self._saved_resume)
        state._maps = self._saved_maps

    def _run(self, loc_result):
        def fake_reloc(x, y, yaw, has_pose=True, map_id=None):
            self.reloc.append((x, y, yaw, map_id))
            return {"uuid": "u-%d" % len(self.reloc)}

        with patch("navigation.agibot_runtime.pose.frames.loc", return_value=loc_result), \
                patch("navigation.agibot_runtime.pose.frames.load_map_pose", return_value=LAST_POSE), \
                patch("navigation.agibot_runtime.pose.localize._relocalize", side_effect=fake_reloc):
            hdslam._resume_map_localization()

    def test_sends_even_when_odom_is_missing(self):
        # 关键回归：以前这里直接 return，等于把唯一的自救手段关掉了。
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        self.assertEqual(len(self.reloc), 1)
        self.assertEqual(state._hd_resume["tries"], 1)
        self.assertFalse(state._hd_resume["done"])
        self.assertIn("GetOdomInfo failed", state._hd_resume["note"])

    def test_waits_for_convergence_before_retrying(self):
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        # 刚发出去 5 秒：不能立刻重发，有可能正在收敛。
        state._hd_resume["sent_at"] = time.time() - 5.0
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        self.assertEqual(len(self.reloc), 1)

    def test_retries_after_confirm_window(self):
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        state._hd_resume["sent_at"] = time.time() - (hdslam.RESUME_CONFIRM + 1)
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        self.assertEqual(len(self.reloc), 2)
        self.assertEqual(state._hd_resume["tries"], 2)
        self.assertFalse(state._hd_resume["done"])

    def test_gives_up_after_max_tries(self):
        state._hd_resume.update(sent_at=time.time() - (hdslam.RESUME_CONFIRM + 1),
                                tries=hdslam.RESUME_MAX_TRIES)
        self._run({"ok": False, "error": "GetOdomInfo failed"})
        self.assertEqual(self.reloc, [])
        self.assertTrue(state._hd_resume["done"])
        self.assertIn(str(hdslam.RESUME_MAX_TRIES), state._hd_resume["note"])

    def test_skips_when_already_localized(self):
        self._run({"ok": True, "confidence": 80})
        self.assertEqual(self.reloc, [])
        self.assertTrue(state._hd_resume["done"])
        self.assertEqual(state._hd_resume["note"], "")

    def test_gives_up_when_no_baseline(self):
        def fake_reloc(*_a, **_k):  # pragma: no cover - 不该被调用
            raise AssertionError("没有基线时不应该发重定位")

        with patch("navigation.agibot_runtime.pose.frames.loc",
                   return_value={"ok": False, "error": "GetOdomInfo failed"}), \
                patch("navigation.agibot_runtime.pose.frames.load_map_pose", return_value=None), \
                patch("navigation.agibot_runtime.pose.localize._relocalize", side_effect=fake_reloc):
            hdslam._resume_map_localization()
        self.assertTrue(state._hd_resume["done"])
        self.assertIn("手动", state._hd_resume["note"])

    def test_window_must_cover_a_cold_chassis_boot(self):
        # nav 常比底盘平台早起几十秒，底盘自己定位好又要 ~2 分钟：
        # 窗口短于这个和，就会出现"底盘刚醒我们已经放弃"。
        self.assertGreaterEqual(hdslam.RESUME_WINDOW, 240.0)
        self.assertGreaterEqual(
            hdslam.RESUME_MAX_TRIES * hdslam.RESUME_CONFIRM,
            hdslam.RESUME_WINDOW * 0.8,
            "重试次数要能撑满窗口，否则等于提前放弃",
        )

    def test_window_expiry_gives_up_with_try_count(self):
        state._hd_resume.update(first_at=time.time() - (hdslam.RESUME_WINDOW + 5),
                                sent_at=time.time() - 60, tries=2)
        saved_mode = state._nav_mode
        saved_map = state._hd_mapping
        state._nav_mode = {"restored": True, "precision": False}
        state._hd_mapping = {"active": False}
        try:
            with patch("navigation.agibot_runtime.pose.frames.loc",
                       return_value={"ok": False, "error": "GetOdomInfo failed"}), \
                    patch("navigation.agibot_runtime.pose.localize._relocalize",
                           side_effect=AssertionError("窗口已过，不该再发")):
                hdslam._resume_localization()
        finally:
            state._nav_mode = saved_mode
            state._hd_mapping = saved_map
        self.assertTrue(state._hd_resume["done"])
        self.assertIn("2", state._hd_resume["note"])
        self.assertIn("手动", state._hd_resume["note"])


if __name__ == "__main__":
    unittest.main()
