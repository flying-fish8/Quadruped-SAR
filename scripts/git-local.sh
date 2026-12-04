#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$PROJECT_ROOT/.git/HEAD" ]]; then
  exec git -C "$PROJECT_ROOT" "$@"
fi
exec git --git-dir="$PROJECT_ROOT/.local-git" --work-tree="$PROJECT_ROOT" "$@"
