#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
CONFIG="${CONFIG:-$PROJECT_ROOT/configs/vision/maixcampro.yaml}"
DRY_RUN=0
SHOW=0
CLEAR=0
LABELS=()

usage() {
  cat <<'EOF'
Usage:
  ./scripts/set_vision_target_labels.sh --show
  ./scripts/set_vision_target_labels.sh --dry-run person bottle
  ./scripts/set_vision_target_labels.sh person
  ./scripts/set_vision_target_labels.sh --clear

Updates vision.target_selector.target_labels in configs/vision/maixcampro.yaml.
Labels are normalized to lowercase because the target selector matches labels
case-insensitively.

Options:
  --show        Print the current target_labels line.
  --dry-run     Show the change without writing the config.
  --clear       Set target_labels to [].
  -h, --help    Show this help.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --show)
      SHOW=1
      ;;
    --dry-run)
      DRY_RUN=1
      ;;
    --clear)
      CLEAR=1
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --*)
      echo "unknown option: $arg" >&2
      usage >&2
      exit 2
      ;;
    *)
      LABELS+=("$arg")
      ;;
  esac
done

if [ ! -f "$CONFIG" ]; then
  echo "config not found: $CONFIG" >&2
  exit 1
fi

if [ "$SHOW" -eq 1 ]; then
  grep -n '^[[:space:]]*target_labels[[:space:]]*:' "$CONFIG" || true
  exit 0
fi

if [ "$CLEAR" -eq 1 ]; then
  LABELS=()
elif [ "${#LABELS[@]}" -eq 0 ]; then
  echo "no labels provided; use --clear to empty target_labels" >&2
  usage >&2
  exit 2
fi

python3 - "$CONFIG" "$DRY_RUN" "${LABELS[@]}" <<'PY'
import json
import re
import shutil
import sys
from datetime import datetime
from pathlib import Path

config = Path(sys.argv[1])
dry_run = sys.argv[2] == "1"
labels = []
seen = set()

for raw in sys.argv[3:]:
    label = raw.strip().lower()
    if not label:
        continue
    if "\n" in label or "\r" in label:
        raise SystemExit("labels must not contain newlines")
    if label not in seen:
        labels.append(label)
        seen.add(label)

text = config.read_text(encoding="utf-8")
lines = text.splitlines()
pattern = re.compile(r"^(\s*target_labels\s*:\s*).*$")

updated = []
old_line = None
new_line = None
changed = False

for line in lines:
    match = pattern.match(line)
    if match and old_line is None:
        old_line = line
        new_line = match.group(1) + json.dumps(labels)
        updated.append(new_line)
        changed = True
    else:
        updated.append(line)

if old_line is None:
    raise SystemExit("target_labels line not found in %s" % config)

print("config: %s" % config)
print("old: %s" % old_line.strip())
print("new: %s" % new_line.strip())

if dry_run:
    print("dry-run: no file written")
    raise SystemExit(0)

if changed:
    backup = config.with_suffix(config.suffix + ".bak." + datetime.now().strftime("%Y%m%d_%H%M%S"))
    shutil.copy2(str(config), str(backup))
    config.write_text("\n".join(updated) + "\n", encoding="utf-8")
    print("backup: %s" % backup)
    print("written")
PY
