#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec /usr/bin/python3 scripts/show_score.py "$@"
