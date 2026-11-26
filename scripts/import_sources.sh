#!/usr/bin/env bash
# Import pinned upstream sources into src/upstream and verify their HEAD SHAs.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

mkdir -p src
vcs import src < storeyloc.repos

# Local patches on top of the pinned upstream (see patches/README.md). Idempotent: a patch that is
# already applied (reverse-applies cleanly) is skipped. The pinned-SHA check below looks at HEAD only.
for p in patches/lidar_localization_ros2/*.patch; do
  [ -e "$p" ] || continue
  repo=src/upstream/lidar_localization_ros2
  if git -C "$repo" apply --reverse --check "$(realpath "$p")" 2>/dev/null; then
    echo "SKIP $p (already applied)"
  else
    git -C "$repo" apply "$(realpath "$p")" || { echo "FAIL could not apply $p" >&2; exit 1; }
    echo "APPLIED $p"
  fi
done

fail=0
current=""
while IFS= read -r line; do
  case "$line" in
    "  "[!\ ]*:) current="${line//[ :]/}" ;;
    *"version:"*)
      want="${line##*version:}"; want="${want// /}"
      got="$(git -C "src/$current" rev-parse HEAD 2>/dev/null || echo missing)"
      if [ "$got" = "$want" ]; then
        echo "OK   $current $got"
      else
        echo "FAIL $current: HEAD=$got expected=$want" >&2
        fail=1
      fi ;;
  esac
done < storeyloc.repos
exit "$fail"
