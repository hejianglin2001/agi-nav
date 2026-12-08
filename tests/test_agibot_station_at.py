"""智元 /state 的 station_id 是当前所在点，不是上次 /goto 的目标。"""
import unittest

from navigation.adapters.agibot import raw_grid_payload, station_at


STATIONS = [
    {"station_id": "1", "x": 0.0, "y": 0.0},
    {"station_id": "2", "x": 1.0, "y": 0.0},
]


class StationAtTest(unittest.TestCase):
    def test_inside_tolerance_is_that_station(self):
        self.assertEqual(station_at({"x": 0.01, "y": 0.0}, STATIONS, 0.02), "1")

    def test_between_stations_is_empty(self):
        self.assertEqual(station_at({"x": 0.5, "y": 0.0}, STATIONS, 0.02), "")

    def test_nearest_wins_when_both_in_range(self):
        self.assertEqual(station_at({"x": 0.01, "y": 0.0}, STATIONS, 2.0), "1")

    def test_no_pose(self):
        self.assertEqual(station_at(None, STATIONS, 0.02), "")


class RawGridPayloadTest(unittest.TestCase):
    def test_keeps_cell_values_and_projection(self):
        body = raw_grid_payload({
            "w": 2, "h": 2, "res": 0.05, "ox": -1.0, "oy": -2.0,
            "data": [0, 255, 80, 0],
        })
        self.assertEqual(body["width"], 2)
        self.assertEqual(body["height"], 2)
        self.assertEqual(body["resolution"], 0.05)
        self.assertEqual(body["origin"], {"x": -1.0, "y": -2.0})
        self.assertEqual(body["data"], [0, 255, 80, 0])

    def test_rejects_short_grid(self):
        self.assertIsNone(raw_grid_payload({
            "w": 2, "h": 2, "res": 0.05, "ox": 0, "oy": 0, "data": [0],
        }))


if __name__ == "__main__":
    unittest.main()
