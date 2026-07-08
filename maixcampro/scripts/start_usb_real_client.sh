#!/usr/bin/env sh
set -eu

APP_ROOT="${APP_ROOT:-/root/rt_robot_maixcampro}"
CONFIG="${CONFIG:-$APP_ROOT/configs/maixcampro_usb_rk_real.json}"
LOG="${LOG:-$APP_ROOT/maix_real_sender.log}"
PIDFILE="${PIDFILE:-$APP_ROOT/maix_sender.pid}"
STARTUP_WAIT_SECONDS="${STARTUP_WAIT_SECONDS:-3}"
TAIL_LINES="${TAIL_LINES:-40}"

cd "$APP_ROOT"
mkdir -p "$(dirname "$LOG")"

if [ -f "$PIDFILE" ]; then
  old_pid="$(cat "$PIDFILE" 2>/dev/null || true)"
  if [ -n "$old_pid" ] && kill -0 "$old_pid" 2>/dev/null; then
    kill "$old_pid" 2>/dev/null || true
    sleep 1
  fi
fi

nohup python3 "$APP_ROOT/src/main.py" --config "$CONFIG" "$@" > "$LOG" 2>&1 &
echo "$!" > "$PIDFILE"
echo "MaixCamPro real client started: pid=$(cat "$PIDFILE") log=$LOG"

sleep "$STARTUP_WAIT_SECONDS"
if ! kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  echo "MaixCamPro real client exited during startup. Recent log:"
  tail -n "$TAIL_LINES" "$LOG" 2>/dev/null || true
  exit 1
fi

echo "MaixCamPro real client is still running after ${STARTUP_WAIT_SECONDS}s."
echo "Recent log:"
tail -n "$TAIL_LINES" "$LOG" 2>/dev/null || true
