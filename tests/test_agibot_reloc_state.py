"""重定位终态：厂家不回包时也要给工作台一个结果。

本版 GDK 的 `/slam/global_loc_response` 我们一次都没收到过（日志里 0 条
`reloc rsp`），`reloc.result` 永远 null。工作台轮询这个字段，就会把"其实已经
定上了"当成"重定位没反应"。这里按定位置信度补一个终态。
"""
import time
import unittest

from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.pose import localize


class RelocStateTest(unittest.TestCase):
    def setUp(self):
        self._reloc = dict(state._reloc)
        self._confident = localize._reloc_confident

    def tearDown(self):
        state._reloc.update(self._reloc)
        localize._reloc_confident = self._confident

    def _reset(self, **kw):
        state._reloc.update(uuid="", result=None, reason="", at=0.0, sent=0.0)
        state._reloc.update(kw)

    def _sent(self, age, confident):
        self._reset(uuid="u1", sent=time.time() - age)
        localize._reloc_confident = lambda: confident

    def test_no_request_means_not_ok(self):
        self._reset()
        self.assertFalse(localize._reloc_state()["ok"])

    def test_infers_success_when_localized(self):
        self._sent(2.0, True)
        out = localize._reloc_state()
        self.assertEqual(out["result"], 1)
        self.assertTrue(out["inferred"])

    def test_pending_right_after_send(self):
        self._sent(0.2, True)
        out = localize._reloc_state()
        self.assertIsNone(out["result"])
        self.assertTrue(out["pending"])

    def test_gives_up_when_never_localized(self):
        self._sent(localize._RELOC_GIVEUP_SEC + 1, False)
        out = localize._reloc_state()
        self.assertEqual(out["result"], -1)
        self.assertIn("没定上", out["reason"])

    def test_vendor_reply_wins(self):
        self._reset(uuid="u1", result=0, reason="匹配失败", at=time.time())
        localize._reloc_confident = lambda: True
        out = localize._reloc_state()
        self.assertEqual(out["result"], 0)
        self.assertEqual(out["reason"], "匹配失败")
        self.assertNotIn("inferred", out)


class CloudKickTest(unittest.TestCase):
    """重定位会把厂家的 /slam/2D_cloud 打断，断了要自己补发 start。

    现场证据：10:45:01 / 11:31:55 两次 `reloc send` 之后点云一帧都不再来，
    直到重新发一次 `{"op":"cloud","action":"start"}` 才恢复。不补发的话
    `_cloud_state` 会一直返回空，网页就一直清着点云。
    """

    def setUp(self):
        self._cloud = dict(state._cloud)
        self._on = state._cloud_on
        self._pub = localize._cloud_pub_cmd
        self.calls = []
        localize._cloud_pub_cmd = lambda action: self.calls.append(action) or {"ok": True}
        state._nav_mode["precision"] = False

    def tearDown(self):
        state._cloud.update(self._cloud)
        state._cloud_on = self._on
        localize._cloud_pub_cmd = self._pub

    def _state(self, points=None, age=0.0, kick=0.0):
        state._cloud.update(points=points or [], at=time.time() - age, kick=kick)

    def test_kicks_stream_when_preview_was_on(self):
        state._cloud_on = True
        self._state(age=5.0)
        out = localize._cloud_state()
        self.assertFalse(out["ok"])
        self.assertEqual(self.calls, ["start"])

    def test_does_not_kick_when_preview_off(self):
        state._cloud_on = False
        self._state(age=5.0)
        localize._cloud_state()
        self.assertEqual(self.calls, [])

    def test_kick_is_throttled(self):
        state._cloud_on = True
        self._state(age=5.0, kick=time.time())
        localize._cloud_state()
        self.assertEqual(self.calls, [])

    def test_fresh_frames_need_no_kick(self):
        state._cloud_on = True
        self._state(points=[(0.0, 0.0)], age=0.5)
        out = localize._cloud_state()
        self.assertTrue(out["ok"])
        self.assertEqual(self.calls, [])

    def test_holds_last_frame_while_preview_on(self):
        state._cloud_on = True
        self._state(points=[(1.0, 2.0)], age=5.0)
        out = localize._cloud_state(live=True)
        self.assertTrue(out["ok"])
        self.assertEqual(out["points"], [(1.0, 2.0)])
        self.assertEqual(self.calls, ["start"])


if __name__ == "__main__":
    unittest.main()
