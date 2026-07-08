#!/usr/bin/env sh
set -u

APP_ROOT="${APP_ROOT:-/root/rt_robot_maixcampro}"
LOG="${LOG:-$APP_ROOT/maix_real_sender.log}"
PIDFILE="${PIDFILE:-$APP_ROOT/maix_sender.pid}"
TAIL_LINES="${TAIL_LINES:-80}"

echo "APP_ROOT=$APP_ROOT"
echo "PIDFILE=$PIDFILE"
echo "LOG=$LOG"

if [ -f "$PIDFILE" ]; then
  pid="$(cat "$PIDFILE" 2>/dev/null || true)"
  echo "pid=$pid"
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    echo "client_process=running"
  else
    echo "client_process=not_running"
  fi
else
  echo "pidfile=missing"
fi

echo
echo "Recent log:"
tail -n "$TAIL_LINES" "$LOG" 2>/dev/null || echo "log file not readable"
