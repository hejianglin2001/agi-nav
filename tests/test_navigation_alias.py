"""智元工作台用 /navigation/* 取数，这里只验别名和 /maps、/state 同源。"""

from fastapi.testclient import TestClient

from navigation.http_app import create_app


class _Service:
    adapter = None

    def maps_catalog(self):
        return {"current_map_id": "snap-1", "items": [{"map_id": "snap-1", "map_name": "G2_map"}]}

    def map_detail(self, map_id):
        if map_id != "snap-1":
            return None
        return {"map_id": "snap-1", "map_name": "G2_map", "stations": [],
                "roles": [], "routes": [], "topology": {"edges": []}}

    def state(self):
        return {"map": {"map_id": "snap-1", "map_name": "G2_map"}, "navigation_status": {"state": "IDLE"}}


def test_navigation_maps_is_maps_catalog():
    client = TestClient(create_app(_Service()))
    assert client.get("/navigation/maps").json() == {"ok": True, **_Service().maps_catalog()}
    assert client.get("/navigation/maps").json() == {**client.get("/maps").json(), "ok": True}


def test_navigation_map_detail_is_map_detail():
    """工作台按 REST 拼 /navigation/maps/{id}；缺这条路由时它一直 404 重试。"""
    client = TestClient(create_app(_Service()))
    body = client.get("/navigation/maps/snap-1").json()
    assert body["ok"] is True
    assert body["map_id"] == "snap-1"
    assert client.get("/maps/snap-1").json() == {k: v for k, v in body.items() if k != "ok"}
    assert client.get("/navigation/maps/nope").status_code == 404


def test_navigation_view_is_state():
    client = TestClient(create_app(_Service()))
    body = client.get("/navigation/view").json()
    # 原有字段必须和 /state 一模一样，只多 ok 和工作台的 navigation 读数块。
    state = client.get("/state").json()
    assert body["ok"] is True
    assert {k: v for k, v in body.items() if k not in ("ok", "navigation")} == state
    assert body["navigation"] == {}
