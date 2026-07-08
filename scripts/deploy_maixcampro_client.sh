#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
MAIX_USER="${MAIX_USER:-root}"
MAIX_DEST="${MAIX_DEST:-/root/rt_robot_maixcampro}"
ARCHIVE="${ARCHIVE:-/tmp/rt_robot_maixcampro.tar.gz}"
START_REAL="${START_REAL:-0}"

cd "$PROJECT_ROOT"

echo "== MaixCAM Reachability =="
if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
  echo "ping $MAIX_IP: ok"
else
  echo "ping $MAIX_IP: failed"
  exit 2
fi

echo
echo "== SSH Access =="
if ! ssh -o ConnectTimeout=3 -o BatchMode=yes -o StrictHostKeyChecking=no \
  "${MAIX_USER}@${MAIX_IP}" true >/dev/null 2>&1; then
  cat <<EOF
SSH is reachable but non-interactive login is not available.

Use one of these options:

1. Install an SSH key on MaixCAM Pro, then rerun this script.
2. Serve a package from RK over the MaixCAM USB network, then pull it from the
   MaixCAM terminal:

   ./scripts/serve_maixcampro_package.sh start

3. Manually copy the local maixcampro/ directory to MaixCAM as:
   ${MAIX_DEST}

After copying, run on MaixCAM Pro:

  cd ${MAIX_DEST}
  ./scripts/probe_camera.sh
  ./scripts/start_usb_real_client.sh

Then verify on RK3588:

  cd ${PROJECT_ROOT}
  TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh
  ./scripts/check_maixcampro_usb.sh
  DURATION=10 ./scripts/record_vision_detection_samples.sh
EOF
  exit 3
fi
echo "ssh ${MAIX_USER}@${MAIX_IP}: ok"

echo
echo "== Package =="
tar --exclude='__pycache__' -czf "$ARCHIVE" -C "$PROJECT_ROOT" maixcampro
ls -lh "$ARCHIVE"

echo
echo "== Deploy =="
ssh -o StrictHostKeyChecking=no "${MAIX_USER}@${MAIX_IP}" "rm -rf '${MAIX_DEST}' && mkdir -p '${MAIX_DEST}'"
scp -o StrictHostKeyChecking=no "$ARCHIVE" "${MAIX_USER}@${MAIX_IP}:/tmp/rt_robot_maixcampro.tar.gz"
ssh -o StrictHostKeyChecking=no "${MAIX_USER}@${MAIX_IP}" \
  "tar -xzf /tmp/rt_robot_maixcampro.tar.gz -C /tmp && cp -a /tmp/maixcampro/. '${MAIX_DEST}/' && chmod +x '${MAIX_DEST}/scripts/'*.sh"

echo "deployed to ${MAIX_USER}@${MAIX_IP}:${MAIX_DEST}"

if [ "$START_REAL" = "1" ]; then
  echo
  echo "== Start Real Client =="
  ssh -o StrictHostKeyChecking=no "${MAIX_USER}@${MAIX_IP}" \
    "cd '${MAIX_DEST}' && ./scripts/probe_camera.sh && ./scripts/start_usb_real_client.sh"
else
  cat <<EOF

To start manually on MaixCAM Pro:

  cd ${MAIX_DEST}
  ./scripts/probe_camera.sh
  ./scripts/start_usb_real_client.sh

Or rerun with START_REAL=1 to start after deployment.

Then verify on RK3588:

  TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh
EOF
fi
