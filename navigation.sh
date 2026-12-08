#!/usr/bin/env bash
# Navigation 启停：bash navigation.sh start|stop|status|restart
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNTIME_DIR="${NAV_RUNTIME_DIR:-$ROOT_DIR/runtime}"
LOG_DIR="$RUNTIME_DIR/logs"
PID_FILE="$RUNTIME_DIR/navigation.pid"
LOG_FILE="$LOG_DIR/navigation.log"
CONFIG_FILE="${NAV_CONFIG:-$ROOT_DIR/config/navigation.json}"
# 显式给了就用给的；没给就自动找（见 resolve_python）。
PYTHON_BIN="${PYTHON_BIN:-}"
DEFAULT_PYTHON=""
LOG_LEVEL="${NAV_LOG_LEVEL:-INFO}"
STOP_TIMEOUT_SEC="${NAV_STOP_TIMEOUT_SEC:-8}"
READY_TIMEOUT_SEC="${NAV_READY_TIMEOUT_SEC:-180}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WS_SETUP="${WS_SETUP:-/home/nvidia/sxy/TianJi/ros2_ws/install/setup.bash}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-50}"

mkdir -p "$LOG_DIR"

log() { echo "[$(date '+%F %T')] $*"; }

pid_alive() {
  local pid="$1"
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null
}

is_nav_pid() {
  local pid="$1"
  [[ -n "$pid" ]] || return 1
  pid_alive "$pid" || return 1
  # 和 list_nav_pids 用同一套判定，避免两处口径不一致。
  list_nav_pids | grep -qx "$pid"
}

read_pid() {
  [[ -f "$PID_FILE" ]] || return 1
  tr -d ' \t\r\n' <"$PID_FILE"
}

source_ros() {
  if [[ ! -f "$ROS_SETUP" ]]; then
    return 0
  fi
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  if [[ -f "$WS_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$WS_SETUP"
  fi
  set -u
  export ROS_DOMAIN_ID
}

config_value() {
  # 读 navigation.json 里一个字符串字段（$1）。读不到就空着，调用方走默认。
  local key="$1" py
  py="$(command -v python3 2>/dev/null || true)"
  [[ -n "$py" && -f "$CONFIG_FILE" ]] || return 0
  "$py" -c 'import json, sys
try:
    cfg = json.load(open(sys.argv[1]))
except Exception:
    raise SystemExit(0)
value = cfg.get(sys.argv[2])
print(value.strip() if isinstance(value, str) else "")' "$CONFIG_FILE" "$key" 2>/dev/null || true
}

resolve_python() {
  # 顺序：显式 PYTHON_BIN → 配置里的 python → 天机 conda → 部署目录自带 venv
  #      → 隔壁的 nav-venv（智元车就是这么放的）→ PATH 里的 python3。
  local candidate
  for candidate in \
    "$PYTHON_BIN" \
    "$(config_value python)" \
    "$DEFAULT_PYTHON" \
    "$ROOT_DIR/.venv/bin/python" \
    "$ROOT_DIR/../nav-venv/bin/python"; do
    if [[ -n "$candidate" && -x "$candidate" ]]; then
      # 归一成绝对路径，别让 ps 里出现 nav/../nav-venv。
      (cd "$(dirname "$candidate")" && printf '%s/%s\n' "$(pwd -P)" "$(basename "$candidate")")
      return 0
    fi
  done
  command -v python3 2>/dev/null || true
}

do_start() {
  PYTHON_BIN="$(resolve_python)"
  if [[ -z "$PYTHON_BIN" || ! -x "$PYTHON_BIN" ]]; then
    log "ERROR: python not found"
    exit 1
  fi
  # 系统 python3 通常没有 fastapi/uvicorn。以前这里直接 nohup，几秒后才在日志里
  # 看到 ModuleNotFoundError: fastapi，看着像"一重启就没了"。先试一次，早报错。
  if ! "$PYTHON_BIN" -c 'import fastapi, uvicorn' >/dev/null 2>&1; then
    log "ERROR: $PYTHON_BIN 缺 fastapi/uvicorn，nav 起不来"
    log "       装依赖，或显式指定：PYTHON_BIN=/path/to/python bash navigation.sh start"
    log "       也可以在 $CONFIG_FILE 里写 \"python\": \"/path/to/python\""
    exit 1
  fi
  log "python: $PYTHON_BIN"
  if [[ ! -f "$CONFIG_FILE" ]]; then
    log "ERROR: config not found: $CONFIG_FILE"
    exit 1
  fi
  do_stop

  # 智元（GDK）的 Python 包和 so 都在厂家镜像里，切 adapter=agibot 时自动挂上，
  # 现场只改 json 就能起，不用再记 PYTHON_BIN / LD_LIBRARY_PATH。
  local adapter
  adapter="$("$PYTHON_BIN" -c 'import json,sys; print(str(json.load(open(sys.argv[1])).get("adapter") or "").strip().lower())' "$CONFIG_FILE")"
  if [[ "$adapter" == "agibot" && -f /home/agi/app/env.sh ]]; then
    set +u
    # shellcheck disable=SC1091
    source /home/agi/app/env.sh
    set -u
  fi

  source_ros
  cd "$ROOT_DIR"
  export PYTHONPATH="$ROOT_DIR${PYTHONPATH:+:$PYTHONPATH}"
  export PYTHONDONTWRITEBYTECODE=1
  export NAV_RUNTIME_DIR="$RUNTIME_DIR"
  if [[ "$adapter" == "agibot" ]]; then
    # GDK 初始化会拉起 glog，默认往当前目录和 $HOME 写日志；统一指到 runtime/logs。
    export GLOG_log_dir="${GLOG_log_dir:-$LOG_DIR}"
  fi
  # 智元 G2 上导航必须跑 1-2 核（perfguard 的 termitech-navigation cgroup）。
  # 这段以前只在车上手改过、仓库里是裸 nohup：一 rsync 部署就被覆盖，进程落回
  # ssh 会话的 cgroup（11-13），和视觉/任务抢核，现场就是"怎么又跑到 11-13 去了"。
  # cgroup 是唯一能"收窄"核的机制：进程一旦落进 11-13 的 cpuset，代码里
  # sched_setaffinity(1,2) 会被内核拒掉（不能超出 cpuset），所以必须启动时就套上。
  # 没有 perfguard 的机器（开发机/别的底盘）不套，免得 g2-cpu-exec 直接失败。
  local launcher=()
  if [[ -f "$ROOT_DIR/g2-cpu-exec.sh" && -d /sys/fs/cgroup/perfguard.slice ]]; then
    launcher=(bash "$ROOT_DIR/g2-cpu-exec.sh" navigation)
  elif [[ "$adapter" == "agibot" ]]; then
    log "WARN: 没套 g2-cpu-exec.sh（缺脚本或没有 perfguard.slice），进程会落在当前会话的核上"
  fi
  nohup ${launcher[@]+"${launcher[@]}"} "$PYTHON_BIN" -m navigation --config "$CONFIG_FILE" --log-level "$LOG_LEVEL" \
    >>"$LOG_FILE" 2>&1 &
  local pid=$!
  disown "$pid" || true
  echo "$pid" >"$PID_FILE"
  sleep 0.4
  # g2-cpu-exec 先建 cgroup、写 taskset，再 exec 成 python；这几步没走完时 argv 还是
  # bash，按 "-m navigation" 认进程会误判成"起来就退出"。给它最多 4 秒走完 execv。
  local waited=0
  while (( waited < 40 )) && { ! pid_alive "$pid" || ! is_nav_pid "$pid"; }; do
    sleep 0.1
    waited=$((waited + 1))
  done
  if ! is_nav_pid "$pid"; then
    log "ERROR: navigation exited immediately; see $LOG_FILE"
    rm -f "$PID_FILE"
    exit 1
  fi
  # 实际生效的核写进日志：以后问"跑哪个核"直接看这行，不用再 ps。
  log "cpu: $(awk '/^Cpus_allowed_list:/ {print $2}' "/proc/$pid/status" 2>/dev/null || echo unknown)"
  local port
  port="$("$PYTHON_BIN" -c 'import json,sys; c=json.load(open(sys.argv[1])); print(int((c.get("http") or {}).get("port") or 8001))' "$CONFIG_FILE")"
  log "navigation starting pid=$pid, waiting for :$port"
  if ! wait_until_ready "$pid" "$port"; then
    exit 1
  fi
  log "navigation ready http://127.0.0.1:${port}/health 可以调用了"
}

port_open() {
  local port="$1"
  timeout 1 bash -c "echo >/dev/tcp/127.0.0.1/${port}" >/dev/null 2>&1
}

wait_until_ready() {
  local pid="$1" port="$2" waited=0
  while (( waited < READY_TIMEOUT_SEC )); do
    if ! pid_alive "$pid"; then
      log "ERROR: navigation exited before it was ready; see $LOG_FILE"
      rm -f "$PID_FILE"
      return 1
    fi
    if port_open "$port"; then
      return 0
    fi
    sleep 1
    waited=$((waited + 1))
    if (( waited % 10 == 0 )); then
      log "still starting, :$port not open yet (${waited}s)"
    fi
  done
  log "ERROR: :$port not open after ${READY_TIMEOUT_SEC}s; see $LOG_FILE"
  return 1
}

list_nav_pids() {
  # 认两种启动方式：`python -m navigation` 和 `python navigation/app.py`（含绝对路径）。
  # 只认 argv[0] 是 python 的进程，不能按"命令行里出现过这个字符串"来判——那样
  # `vim navigation/app.py`、`bash -c '... -m navigation ...'` 之类都会误命中。
  ps -eww -o pid=,args= 2>/dev/null | awk -v me="$$" '
    {
      pid = $1
      if (pid == me) next
      line = $0
      sub(/^[ \t]*[0-9]+[ \t]+/, "", line)
      n = split(line, f, /[ \t]+/)
      if (n < 3) next
      if (f[1] !~ /(^|\/)python[0-9.]*$/) next
      for (i = 2; i < n; i++) {
        if (f[i] == "-m" && f[i + 1] ~ /^navigation(\.app)?$/) { print pid; next }
      }
      for (i = 2; i <= n; i++) {
        if (f[i] ~ /(^|\/)navigation\/app\.py$/) { print pid; next }
      }
    }'
}

do_stop() {
  local pids left waited
  pids="$(list_nav_pids)"
  if [[ -z "${pids//[$' \t\r\n']/}" ]]; then
    rm -f "$PID_FILE"
    log "navigation stopped"
    return 0
  fi
  log "stopping navigation pid=$(echo "$pids" | tr '\n' ' ')"
  # shellcheck disable=SC2086
  kill -TERM $pids 2>/dev/null || true
  waited=0
  while [[ -n "$(list_nav_pids)" ]] && (( waited < STOP_TIMEOUT_SEC )); do
    sleep 1
    waited=$((waited + 1))
  done
  left="$(list_nav_pids)"
  if [[ -n "${left//[$' \t\r\n']/}" ]]; then
    log "navigation still running, killing pid=$(echo "$left" | tr '\n' ' ')"
    # shellcheck disable=SC2086
    kill -KILL $left 2>/dev/null || true
    sleep 0.3
  fi
  left="$(list_nav_pids)"
  rm -f "$PID_FILE"
  if [[ -n "${left//[$' \t\r\n']/}" ]]; then
    log "ERROR: navigation still running pid=$(echo "$left" | tr '\n' ' ')"
    exit 1
  fi
  log "navigation stopped"
}

do_status() {
  local pid
  pid="$(read_pid 2>/dev/null || true)"
  if is_nav_pid "$pid"; then
    log "navigation running pid=$pid log=$LOG_FILE"
    ps -p "$pid" -o pid=,etime=,args=
    return 0
  fi
  if [[ -n "$pid" ]]; then
    log "navigation not running (stale pid=$pid)"
    return 1
  fi
  log "navigation not running"
  return 1
}

case "${1:-}" in
  start) do_start ;;
  stop) do_stop ;;
  status) do_status ;;
  restart)
    do_start
    ;;
  *)
    echo "Usage: $0 {start|stop|status|restart}"
    exit 2
    ;;
esac
