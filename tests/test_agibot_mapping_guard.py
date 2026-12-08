"""建图期间不许重启厂家导航。

建图会话活在 quark_navigation 进程里，杀掉等于把正在建的地图作废。
现场（11-27）调一次速度就把 13:17 开始的建图打死，最后只存下 0 个点的半张图，
所以 `_restart_pnc` 在建图中必须直接拒绝，连 sudo kill 都不许调。
"""
import unittest

from navigation.agibot_runtime.base import state
from navigation.agibot_runtime.motion import avoid


class MappingGuardTest(unittest.TestCase):
    def setUp(self):
        self._mapping = state._mapping_active
        self._pids = avoid._pnc_pids
        self._run = avoid.subprocess.run

    def tearDown(self):
        state._mapping_active = self._mapping
        avoid._pnc_pids = self._pids
        avoid.subprocess.run = self._run

    def test_restart_pnc_refuses_while_mapping(self):
        state._mapping_active = True
        avoid._pnc_pids = lambda: [4242]
        avoid.subprocess.run = lambda *a, **k: self.fail("建图中不该调 sudo kill")
        out = avoid._restart_pnc()
        self.assertFalse(out["ok"])
        self.assertIn("建图", out["error"])

    def test_restart_pnc_still_reports_missing_pnc(self):
        state._mapping_active = False
        avoid._pnc_pids = lambda: []
        out = avoid._restart_pnc()
        self.assertFalse(out["ok"])
        self.assertIn("没找到", out["error"])


if __name__ == "__main__":
    unittest.main()
