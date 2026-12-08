"""货架绑定在这份构建里不提供。接口留着，避免 /shelves 直接 500。"""

from __future__ import annotations


def _no():
    return {
        "accepted": False,
        "terminal_state": "REJECTED",
        "error_code": "NAVIGATION_UNAVAILABLE",
        "message": "shelf bindings are not in this build",
    }


class ShelfService:
    def __init__(self, service):
        self.service = service

    def owns(self, request_id):
        return False

    def busy(self):
        return False

    def get(self, identity):
        return _no()

    def put(self, body):
        return _no()

    def resolve(self, body):
        return _no()
