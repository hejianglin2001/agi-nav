"""Durable goto identities. A possibly sent physical request is never replayed.

Only the NavigationService writes this store; the process lock is held until close.
A missing/locked/unwritable durable store is a startup error, never memory fallback.
"""
from __future__ import annotations

import fcntl
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import threading
import time
from typing import Any


class IdentityConflict(ValueError):
    pass


def request_digest(body: dict[str, Any]) -> str:
    normalized = dict(body)
    normalized.pop("request_id", None)
    normalized.pop("idempotency_key", None)
    normalized["task_id"] = str(body["task_id"])
    normalized["station_id"] = str(body["station_id"]).strip()
    normalized["timeout_sec"] = float(body["timeout_sec"])
    encoded = json.dumps(normalized, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    return hashlib.sha256(encoded.encode()).hexdigest()


def target_binding(config: dict[str, Any]) -> str:
    adapter = str(config.get("adapter") or "agibot").strip().lower()
    return json.dumps({"adapter": adapter}, sort_keys=True)


def with_runtime_store(config: dict[str, Any]) -> dict[str, Any]:
    """Production assembly always selects a stable store outside the source tree."""
    result = dict(config)
    raw = result.get("request_store") or {}
    if not isinstance(raw, dict):
        raise ValueError("request_store must be an object")
    options = dict(raw)
    path = str(options.get("path") or os.environ.get("NAV_REQUEST_STORE") or "").strip()
    if not path:
        directory = os.environ.get("NAV_RUNTIME_DIR")
        if not directory:
            state = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
            suffix = hashlib.sha256(target_binding(config).encode()).hexdigest()[:16]
            directory = str(state / "termitech/navigation" / suffix)
        path = str(Path(directory) / "requests.sqlite3")
    if path == ":memory:":
        raise ValueError("NavigationApp requires a durable request_store path")
    options["path"] = path
    result["request_store"] = options
    return result


class RequestStore:
    def __init__(self, path: str, binding: str) -> None:
        self.path = str(path)
        self._lock = threading.Lock()
        self._owner = None
        self._db = None
        try:
            if self.path != ":memory:":
                dest = Path(self.path).expanduser().resolve()
                dest.parent.mkdir(parents=True, exist_ok=True)
                self.path = str(dest)
                self._owner = open(str(dest) + ".owner", "a+b")
                os.chmod(str(dest) + ".owner", 0o600)
                try:
                    fcntl.flock(self._owner.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                except OSError as exc:
                    raise RuntimeError("navigation request store is owned by another process") from exc
            self._db = sqlite3.connect(self.path, timeout=2.0, check_same_thread=False)
            self._db.execute("PRAGMA busy_timeout=2000")
            self._db.execute("PRAGMA journal_mode=WAL")
            self._db.execute("PRAGMA synchronous=FULL")
            self._db.execute("CREATE TABLE IF NOT EXISTS meta (name TEXT PRIMARY KEY, value TEXT NOT NULL)")
            self._db.execute("CREATE TABLE IF NOT EXISTS goto_requests (request_id TEXT PRIMARY KEY, idempotency_key TEXT UNIQUE NOT NULL, digest TEXT NOT NULL, action TEXT NOT NULL, phase TEXT NOT NULL, updated_ns INTEGER NOT NULL)")
            self._db.execute("CREATE TABLE IF NOT EXISTS goto_metadata (request_id TEXT PRIMARY KEY, payload TEXT NOT NULL)")
            with self._db:
                old = self._db.execute("SELECT value FROM meta WHERE name='target_binding'").fetchone()
                if old is not None and old[0] != binding:
                    raise RuntimeError("navigation request store belongs to a different adapter target")
                self._db.execute("INSERT OR IGNORE INTO meta VALUES ('target_binding', ?)", (binding,))
            if self.path != ":memory:":
                os.chmod(self.path, 0o600)
        except Exception:
            self.close()
            raise

    def recover(self) -> list[dict[str, Any]]:
        """Return all handles; unfinished records are not resumed or replayed."""
        with self._lock, self._db:
            rows = self._db.execute("SELECT request_id, action, phase FROM goto_requests ORDER BY updated_ns").fetchall()
            actions = []
            for request_id, encoded, phase in rows:
                action = json.loads(encoded)
                if phase == "PREPARED":
                    action.update(state="FAILED", terminal_state="FAILED", error_code="NAVIGATION_INTERRUPTED", message="service restarted before dispatch; request was not sent", dispatch_phase="TERMINAL")
                    self._update(action, "TERMINAL")
                elif phase != "TERMINAL":
                    action.update(state="UNKNOWN", terminal_state=None, error_code="EXECUTION_UNKNOWN", message="service restarted after dispatch boundary; reconcile or cancel original request before new work", dispatch_phase="UNCERTAIN")
                    self._update(action, "UNCERTAIN")
                actions.append(action)
            return actions

    def lookup(self, request_id: str, key: str, digest: str) -> dict[str, Any] | None:
        with self._lock:
            by_id = self._db.execute("SELECT request_id,idempotency_key,digest,action FROM goto_requests WHERE request_id=?", (request_id,)).fetchone()
            by_key = self._db.execute("SELECT request_id,idempotency_key,digest,action FROM goto_requests WHERE idempotency_key=?", (key,)).fetchone()
            if by_id and (by_id[1] != key or by_id[2] != digest):
                raise IdentityConflict("request_id already belongs to a different key or request body")
            if by_key and by_key[2] != digest:
                raise IdentityConflict("idempotency_key reused with a different request body")
            if by_id and by_key and by_id[0] != by_key[0]:
                raise IdentityConflict("request_id and idempotency_key identify different requests")
            existing = by_id or by_key
            return json.loads(existing[3]) if existing else None

    def insert(self, action: dict[str, Any], digest: str, *, metadata: dict | None = None) -> None:
        with self._lock, self._db:
            self._db.execute("INSERT INTO goto_requests VALUES(?,?,?,?,?,?)", (action["request_id"], action["idempotency_key"], digest, json.dumps(action, ensure_ascii=False, allow_nan=False), "PREPARED", time.time_ns()))
            if metadata is not None:
                self._write_metadata(action["request_id"], metadata)

    def save(self, action: dict[str, Any], phase: str, *, metadata: dict | None = None) -> None:
        with self._lock, self._db:
            self._update(action, phase)
            if metadata is not None:
                self._write_metadata(action["request_id"], metadata)

    def metadata(self, request_id: str) -> dict | None:
        with self._lock:
            row = self._db.execute("SELECT payload FROM goto_metadata WHERE request_id=?", (request_id,)).fetchone()
            return json.loads(row[0]) if row else None

    def _write_metadata(self, request_id: str, metadata: dict) -> None:
        self._db.execute("INSERT OR REPLACE INTO goto_metadata VALUES(?,?)",
                         (request_id, json.dumps(metadata, ensure_ascii=False, allow_nan=False)))

    def _update(self, action: dict[str, Any], phase: str) -> None:
        count = self._db.execute("UPDATE goto_requests SET action=?,phase=?,updated_ns=? WHERE request_id=?", (json.dumps(action, ensure_ascii=False, allow_nan=False), phase, time.time_ns(), action["request_id"])).rowcount
        if count != 1:
            raise RuntimeError("navigation request identity missing from ledger")

    def close(self) -> None:
        if self._db is not None:
            self._db.close()
            self._db = None
        if self._owner is not None:
            self._owner.close()
            self._owner = None
