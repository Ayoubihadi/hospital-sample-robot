#!/usr/bin/env bash
# Copies the project into ~/turtlebot2_config, where the scripts expect to find each other.
# Files that already exist are kept. Use --force to replace them (the old copy is saved as *.bak).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="$HOME/turtlebot2_config"
FORCE=0; [[ "${1:-}" == "--force" ]] && FORCE=1
mkdir -p "$DEST"
copied=0; kept=0
for f in "$HERE"/robot/* "$HERE"/web/*.py "$HERE"/config/*; do
  [[ -f "$f" ]] || continue
  t="$DEST/$(basename "$f")"
  if [[ -e "$t" ]]; then
    cmp -s "$f" "$t" && continue
    if [[ $FORCE == 0 ]]; then echo "kept:     $t"; kept=$((kept + 1)); continue; fi
    cp -p "$t" "$t.bak"
  fi
  cp "$f" "$t"; copied=$((copied + 1))
done
echo "$copied file(s) copied to $DEST, $kept kept."
[[ $kept -gt 0 ]] && echo "To replace the kept files: bash install.sh --force"
exit 0
