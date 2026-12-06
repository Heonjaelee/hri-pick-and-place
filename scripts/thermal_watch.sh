#!/usr/bin/env bash
# CPU 온도 1초 기록 + 워치독. 문턱(기본 95°C) 이상이면 대상 PID 를 종료한다.
#   thermal_watch.sh <로그파일> [대상PID] [문턱°C] [기록초]
# 대상 PID 가 끝나면 같이 끝난다. 기록초를 주면 그 시간 뒤 대상을 종료하고 끝낸다.
LOG="$1"; PID="${2:-}"; LIMIT="${3:-95}"; DURATION="${4:-0}"
# coretemp(인텔) Package 온도, 없으면 k10temp(AMD)
SENSOR=""
for h in /sys/class/hwmon/hwmon*; do
  case "$(cat $h/name)" in coretemp|k10temp) SENSOR="$h/temp1_input"; break;; esac
done
[ -z "$SENSOR" ] && { echo "[thermal] 온도 센서 없음" >&2; exit 1; }

echo "time cpu_C avg_mhz load1 note" > "$LOG"
# 대상이 셸 래퍼일 수 있으므로 자식 프로세스까지 끈다
stop_target() { pkill -P "$PID" 2>/dev/null; kill "$PID" 2>/dev/null; }

START=$(date +%s); MAX=0
while :; do
  T=$(( $(cat "$SENSOR") / 1000 ))
  MHZ=$(awk '/cpu MHz/ {s+=$4; n++} END {printf "%d", s/n}' /proc/cpuinfo)
  LOAD=$(cut -d' ' -f1 /proc/loadavg)
  NOTE=""
  [ "$T" -gt "$MAX" ] && MAX=$T
  if [ -n "$PID" ] && [ "$T" -ge "$LIMIT" ]; then
    NOTE="WATCHDOG ${T}C>=${LIMIT}C kill $PID"; stop_target
  fi
  echo "$(date +%H:%M:%S) $T $MHZ $LOAD $NOTE" >> "$LOG"
  [ -n "$NOTE" ] && { echo "[thermal] $NOTE" >&2; break; }
  if [ -n "$PID" ] && ! kill -0 "$PID" 2>/dev/null; then echo "[thermal] 대상 종료됨" >&2; break; fi
  if [ "$DURATION" -gt 0 ] && [ $(( $(date +%s) - START )) -ge "$DURATION" ]; then
    [ -n "$PID" ] && stop_target; break
  fi
  sleep 1
done
echo "[thermal] 최고 ${MAX}°C, 로그 $LOG"
