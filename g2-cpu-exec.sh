#!/usr/bin/env bash
set -euo pipefail

case "${1:-}" in
  vision) cpus=4-7 ;;
  navigation) cpus=1-2 ;;
  *) echo 'usage: g2-cpu-exec.sh vision|navigation command [args...]' >&2; exit 2 ;;
esac
group="/sys/fs/cgroup/perfguard.slice/termitech-$1"
shift
mkdir -p -- "$group"
if [[ -z "$(<"$group/cpuset.cpus")" ]]; then
  printf '%s\n' "$cpus" > "$group/cpuset.cpus"
fi
actual=$(<"$group/cpuset.cpus.effective")
if [[ "$actual" != "$cpus" ]]; then
  printf '[CPU] %s effective=%s expected=%s\n' "$group" "$actual" "$cpus" >&2
  exit 1
fi
printf '%s\n' "$$" > "$group/cgroup.procs"
taskset -pc "$cpus" "$$" >/dev/null
printf '[CPU] pid=%s group=%s allowed=%s\n' "$$" "${group##*/}" "$(awk '/^Cpus_allowed_list:/ {print $2}' "/proc/$$/status")"
exec "$@"
