#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
HTTP_PORT="${HTTP_PORT:-18080}"
DIST_DIR="${DIST_DIR:-$PROJECT_ROOT/dist}"
ARCHIVE_NAME="${ARCHIVE_NAME:-rt_robot_maixcampro.tar.gz}"
INSTALLER_NAME="${INSTALLER_NAME:-install_maixcampro_from_rk.sh}"
PIDFILE="${PIDFILE:-$DIST_DIR/maixcampro_package_http.pid}"
LOGFILE="${LOGFILE:-$DIST_DIR/maixcampro_package_http.log}"
ACTION="${1:-start}"

cd "$PROJECT_ROOT"

archive_path="$DIST_DIR/$ARCHIVE_NAME"
installer_path="$DIST_DIR/$INSTALLER_NAME"
url="http://$RK_USB_IP:$HTTP_PORT/$ARCHIVE_NAME"
installer_url="http://$RK_USB_IP:$HTTP_PORT/$INSTALLER_NAME"

is_running() {
  [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE" 2>/dev/null)" 2>/dev/null
}

make_package() {
  mkdir -p "$DIST_DIR"
  tar --exclude='__pycache__' -czf "$archive_path" -C "$PROJECT_ROOT" maixcampro
  cat > "$installer_path" <<EOF
#!/usr/bin/env sh
set -eu

ARCHIVE_URL="$url"
ARCHIVE="/tmp/$ARCHIVE_NAME"
APP_ROOT="\${APP_ROOT:-/root/rt_robot_maixcampro}"
START_CLIENT="\${START_CLIENT:-1}"

echo "Downloading MaixCAM client package from \$ARCHIVE_URL"
if command -v wget >/dev/null 2>&1; then
  wget -O "\$ARCHIVE" "\$ARCHIVE_URL"
elif command -v curl >/dev/null 2>&1; then
  curl -L -o "\$ARCHIVE" "\$ARCHIVE_URL"
elif command -v python3 >/dev/null 2>&1; then
  python3 - "\$ARCHIVE_URL" "\$ARCHIVE" <<'PY'
import sys
import urllib.request

url, output = sys.argv[1], sys.argv[2]
with urllib.request.urlopen(url, timeout=20) as response:
    data = response.read()
with open(output, "wb") as handle:
    handle.write(data)
print("downloaded_bytes=%d" % len(data))
PY
else
  echo "No wget, curl, or python3 found for download." >&2
  exit 2
fi

echo "Installing to \$APP_ROOT"
rm -rf "\$APP_ROOT" /tmp/maixcampro
tar -xzf "\$ARCHIVE" -C /tmp
mkdir -p "\$APP_ROOT"
cp -a /tmp/maixcampro/. "\$APP_ROOT/"
chmod +x "\$APP_ROOT"/scripts/*.sh

echo "Installed MaixCAM client files:"
ls -la "\$APP_ROOT"

if [ "\$START_CLIENT" = "1" ]; then
  cd "\$APP_ROOT"
  ./scripts/probe_camera.sh
  ./scripts/start_usb_real_client.sh
else
  echo "START_CLIENT=0, not starting client."
  echo "Manual start:"
  echo "  cd \$APP_ROOT"
  echo "  ./scripts/probe_camera.sh"
  echo "  ./scripts/start_usb_real_client.sh"
fi
EOF
  chmod +x "$installer_path"
}

print_maix_commands() {
  cat <<EOF

On MaixCAM Pro, run one of these download commands:

  wget -O - $installer_url | sh

If wget cannot stream to sh:

  curl -L $installer_url | sh

Manual package download:

  wget -O /tmp/$ARCHIVE_NAME $url

If wget is not available:

  curl -L -o /tmp/$ARCHIVE_NAME $url

Then install and start the real camera client on MaixCAM Pro:

  rm -rf /root/rt_robot_maixcampro /tmp/maixcampro
  tar -xzf /tmp/$ARCHIVE_NAME -C /tmp
  mkdir -p /root/rt_robot_maixcampro
  cp -a /tmp/maixcampro/. /root/rt_robot_maixcampro/
  chmod +x /root/rt_robot_maixcampro/scripts/*.sh
  cd /root/rt_robot_maixcampro
  ./scripts/probe_camera.sh
  ./scripts/start_usb_real_client.sh

Then verify on RK3588:

  cd $PROJECT_ROOT
  TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh
EOF
}

case "$ACTION" in
  start)
    make_package
    if is_running; then
      echo "MaixCAM package server already running: pid=$(cat "$PIDFILE")"
    else
      (
        cd "$DIST_DIR"
        nohup python3 -m http.server "$HTTP_PORT" --bind "$RK_USB_IP" > "$LOGFILE" 2>&1 &
        echo "$!" > "$PIDFILE"
      )
      sleep 1
    fi
    echo "archive: $archive_path"
    ls -lh "$archive_path"
    echo "server: $url"
    echo "installer: $installer_url"
    echo "pid: $(cat "$PIDFILE" 2>/dev/null || echo unknown)"
    print_maix_commands
    ;;
  stop)
    if is_running; then
      kill "$(cat "$PIDFILE")"
      rm -f "$PIDFILE"
      echo "MaixCAM package server stopped"
    else
      rm -f "$PIDFILE"
      echo "MaixCAM package server is not running"
    fi
    ;;
  status)
    if is_running; then
      echo "MaixCAM package server running: pid=$(cat "$PIDFILE") url=$url"
    else
      echo "MaixCAM package server is not running"
    fi
    if [ -f "$archive_path" ]; then
      ls -lh "$archive_path"
    fi
    if [ -f "$installer_path" ]; then
      ls -lh "$installer_path"
    fi
    ;;
  *)
    echo "usage: $0 {start|stop|status}" >&2
    exit 2
    ;;
esac
