#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
RUNBOOK="$PROJECT_ROOT/docs/07_field_demo_runbook.md"

if [ ! -f "$RUNBOOK" ]; then
  echo "field demo runbook missing: $RUNBOOK" >&2
  exit 2
fi

cat <<EOF
RT Robot field demo runbook:
  $RUNBOOK

Safe top-level status:
  cd $PROJECT_ROOT
  ./scripts/verify_three_part_integration_pipeline.sh --quick --write-record

Current highest-priority field actions:
  1. MaixCAM terminal:
     wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh

  2. STM32 USB-UART loopback:
     - Disconnect USB-UART TX/RX from STM32 pins.
     - Short USB-UART TX to RX.
     - Do not short VCC.
     ./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record

Runbook preview:
EOF

sed -n '1,220p' "$RUNBOOK"
