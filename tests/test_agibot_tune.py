"""调参操作单：重启还在跑时停在 RESTARTING，结束后带上生效参数。"""
import os
import tempfile
import unittest

from navigation.agibot_tune import fold, get_op, new_op, put_op


class TuneOpTest(unittest.TestCase):
    def test_restart_progress_then_applied(self):
        op = new_op("avoid_3d", {"on": False})
        running = fold(op, {"busy": True, "stage": "等 launcher 把导航拉起来", "elapsed": 1.2}, None)
        self.assertEqual(running["state"], "RESTARTING")
        self.assertIn("launcher", running["stage"])
        self.assertIsNone(running["applied"])
        done = fold(running, {"busy": False, "finished": 1, "result": {"ok": True}}, {"enable_3d": False, "vx": 0.15})
        self.assertEqual(done["state"], "SUCCEEDED")
        self.assertEqual(done["applied"]["enable_3d"], False)

    def test_survives_process_restart(self):
        op = new_op("speed", {"vx": 0.2})
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "tune_ops.json")
            put_op(path, op)
            self.assertEqual(get_op(path, op["operation_id"])["request"]["vx"], 0.2)

    def test_restart_failure(self):
        op = new_op("inflation", {"radius": 0.4})
        failed = fold(op, {"busy": False, "result": {"ok": False, "error": "没配 sudo 密码"}}, None)
        self.assertEqual(failed["state"], "FAILED")
        self.assertIn("sudo", failed["message"])


if __name__ == "__main__":
    unittest.main()
