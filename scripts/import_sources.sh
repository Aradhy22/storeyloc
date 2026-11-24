#!/usr/bin/env bash
# Import pinned upstream sources into src/upstream and verify their HEAD SHAs.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

mkdir -p src
vcs import src < storeyloc.repos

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
