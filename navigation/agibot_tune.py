"""8001 调参操作单。写在 runtime 里，厂家导航重启或本进程 execv 之后还能按 ID 查。"""
from __future__ import annotations

import json
import os
import threading
import time
import uuid
from typing import Any, Dict, Optional

_lock = threading.Lock()


def ops_path() -> str:
    from navigation.agibot_runtime import config

    return os.path.join(os.path.dirname(config.NAV_SPEED_FILE), "tune_ops.json")


def _read(path: str) -> Dict[str, Any]:
    try:
        with open(path) as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _write(path: str, data: Dict[str, Any]) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as handle:
        json.dump(data, handle, ensure_ascii=False)
    os.replace(tmp, path)


def put_op(path: str, op: Dict[str, Any]) -> Dict[str, Any]:
    with _lock:
        data = _read(path)
        data[op["operation_id"]] = op
        _write(path, data)
    return op


def get_op(path: str, operation_id: str) -> Optional[Dict[str, Any]]:
    with _lock:
        op = _read(path).get(operation_id)
    return dict(op) if isinstance(op, dict) else None


def new_op(kind: str, request: Dict[str, Any]) -> Dict[str, Any]:
    now = time.time()
    return {
        "operation_id": uuid.uuid4().hex[:12],
        "kind": kind,
        "request": request,
        "state": "ACCEPTED",
        "stage": "写入配置",
        "restart": None,
        "applied": None,
        "message": "",
        "created": now,
        "updated": now,
    }


def fold(record: Dict[str, Any], restart: Optional[Dict[str, Any]], applied: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """把重启进度折进操作单。重启还在跑就停在 RESTARTING。"""
    out = dict(record)
    out["updated"] = time.time()
    snap = restart or {}
    if snap.get("busy"):
        out["state"] = "RESTARTING"
        out["stage"] = str(snap.get("stage") or "重启导航")
        out["restart"] = {
            "busy": True,
            "stage": out["stage"],
            "elapsed": snap.get("elapsed"),
        }
        return out
    result = snap.get("result") if isinstance(snap.get("result"), dict) else None
    if result is not None and result.get("ok") is False and not result.get("skipped"):
        out["state"] = "FAILED"
        out["stage"] = str(snap.get("stage") or "重启失败")
        out["message"] = str(result.get("error") or "导航重启失败")
    else:
        out["state"] = "SUCCEEDED"
        out["stage"] = "已生效" if result or snap.get("finished") else out.get("stage") or "已生效"
        out["message"] = ""
    out["restart"] = {
        "busy": False,
        "stage": out["stage"],
        "result": result,
    }
    if applied is not None:
        out["applied"] = applied
    return out
