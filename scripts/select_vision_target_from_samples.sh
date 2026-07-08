#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
SAMPLE_FILE="${SAMPLE_FILE:-}"
MIN_COUNT="${MIN_COUNT:-1}"
MIN_SCORE="${MIN_SCORE:-0.0}"
MODE="show"
DRY_RUN=0
LABELS=()

usage() {
  cat <<'EOF'
Usage:
  ./scripts/select_vision_target_from_samples.sh [--sample-file=PATH]
  ./scripts/select_vision_target_from_samples.sh --auto [--dry-run] [--min-count=N] [--min-score=S]
  ./scripts/select_vision_target_from_samples.sh --apply label [label ...] [--dry-run]

Reads a Vision Detection Samples markdown record and helps choose target labels
for configs/vision/maixcampro.yaml.

Default behavior prints the detected label ranking and the next safe commands.

Options:
  --sample-file=PATH  Use a specific *_vision_detection_samples.md record.
  --auto              Pick the highest-count label passing thresholds.
  --apply LABEL...    Apply explicit labels to target_labels.
  --dry-run           Show target_labels change without writing config.
  --min-count=N       Minimum detection count for --auto. Default: 1.
  --min-score=S       Minimum max score for --auto. Default: 0.0.
  --show              Print ranking only.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --sample-file=*)
      SAMPLE_FILE="${arg#*=}"
      ;;
    --auto)
      MODE="auto"
      ;;
    --apply)
      MODE="apply"
      ;;
    --dry-run)
      DRY_RUN=1
      ;;
    --min-count=*)
      MIN_COUNT="${arg#*=}"
      ;;
    --min-score=*)
      MIN_SCORE="${arg#*=}"
      ;;
    --show)
      MODE="show"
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

cd "$PROJECT_ROOT"

if [ -z "$SAMPLE_FILE" ]; then
  SAMPLE_FILE="$(ls -1t "$PROJECT_ROOT"/docs/03_test_records/*_vision_detection_samples.md 2>/dev/null | head -n 1 || true)"
fi

if [ -z "$SAMPLE_FILE" ] || [ ! -f "$SAMPLE_FILE" ]; then
  cat <<EOF
No vision detection sample record found.

First start the MaixCAM client, then record samples on RK:

  DURATION=10 ./scripts/record_vision_detection_samples.sh

Then run this script again.
EOF
  exit 2
fi

python3 - "$SAMPLE_FILE" "$MODE" "$MIN_COUNT" "$MIN_SCORE" "${LABELS[@]}" <<'PY'
import json
import re
import sys
from pathlib import Path

sample = Path(sys.argv[1])
mode = sys.argv[2]
min_count = int(sys.argv[3])
min_score = float(sys.argv[4])
explicit_labels = [item.strip().lower() for item in sys.argv[5:] if item.strip()]

rows = []
table_re = re.compile(
    r"^\|\s*`?(?P<label>[^`|]+?)`?\s*\|\s*(?P<count>\d+)\s*\|\s*"
    r"(?P<score>[0-9.]+)\s*\|\s*(?P<area>\d+)\s*\|\s*`?(?P<bbox>[^`|]*)`?\s*\|"
)

for line in sample.read_text(encoding="utf-8").splitlines():
    match = table_re.match(line.strip())
    if not match:
        continue
    rows.append({
        "label": match.group("label").strip().lower(),
        "count": int(match.group("count")),
        "max_score": float(match.group("score")),
        "max_area": int(match.group("area")),
        "bbox": match.group("bbox"),
    })

rows.sort(key=lambda item: (-item["count"], -item["max_score"], -item["max_area"], item["label"]))

print("sample_file=%s" % sample)
if rows:
    print("detected_labels=%d" % len(rows))
    print()
    print("| Rank | Label | Count | Max Score | Max Area | Example BBox |")
    print("|---:|---|---:|---:|---:|---|")
    for index, item in enumerate(rows, start=1):
        print("| %d | `%s` | %d | %.3f | %d | `%s` |" % (
            index, item["label"], item["count"], item["max_score"], item["max_area"], item["bbox"]
        ))
else:
    print("detected_labels=0")
    print("No labels found in the sample record.")

selected = []
if mode == "apply":
    selected = explicit_labels
elif mode == "auto":
    for item in rows:
        if item["count"] >= min_count and item["max_score"] >= min_score:
            selected = [item["label"]]
            break

print()
print("mode=%s" % mode)
print("thresholds=min_count:%d min_score:%.3f" % (min_count, min_score))
print("selected=%s" % (",".join(selected) if selected else "none"))

if mode == "auto" and not selected:
    print()
    print("AUTO_SELECT_FAIL: no label passed thresholds")
    sys.exit(3)

if mode == "apply" and not selected:
    print()
    print("APPLY_FAIL: no labels provided after --apply")
    sys.exit(2)

if selected:
    print()
    print("set_target_command=./scripts/set_vision_target_labels.sh %s" % " ".join(json.dumps(item) for item in selected))
PY

if [ "$MODE" = "auto" ] || [ "$MODE" = "apply" ]; then
  mapfile -t selected_labels < <(python3 - "$SAMPLE_FILE" "$MODE" "$MIN_COUNT" "$MIN_SCORE" "${LABELS[@]}" <<'PY'
import re
import sys
from pathlib import Path

sample = Path(sys.argv[1])
mode = sys.argv[2]
min_count = int(sys.argv[3])
min_score = float(sys.argv[4])
explicit = [item.strip().lower() for item in sys.argv[5:] if item.strip()]

if mode == "apply":
    for item in explicit:
        print(item)
    raise SystemExit(0)

rows = []
table_re = re.compile(r"^\|\s*`?(?P<label>[^`|]+?)`?\s*\|\s*(?P<count>\d+)\s*\|\s*(?P<score>[0-9.]+)\s*\|\s*(?P<area>\d+)\s*\|")
for line in sample.read_text(encoding="utf-8").splitlines():
    match = table_re.match(line.strip())
    if not match:
        continue
    rows.append((match.group("label").strip().lower(), int(match.group("count")), float(match.group("score")), int(match.group("area"))))
rows.sort(key=lambda item: (-item[1], -item[2], -item[3], item[0]))
for label, count, score, _area in rows:
    if count >= min_count and score >= min_score:
        print(label)
        break
PY
)
  if [ "${#selected_labels[@]}" -eq 0 ]; then
    exit 3
  fi
  if [ "$DRY_RUN" -eq 1 ]; then
    "$PROJECT_ROOT/scripts/set_vision_target_labels.sh" --dry-run "${selected_labels[@]}"
  else
    "$PROJECT_ROOT/scripts/set_vision_target_labels.sh" "${selected_labels[@]}"
  fi
else
  cat <<EOF

Next commands:
  ./scripts/select_vision_target_from_samples.sh --auto --dry-run
  ./scripts/select_vision_target_from_samples.sh --apply <label> --dry-run
  ./scripts/set_vision_target_labels.sh <label>
EOF
fi
