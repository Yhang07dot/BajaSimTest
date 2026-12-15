#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
source scripts/check_env.sh
if [[ ! -f install/setup.bash ]]; then
  echo 'Run ./build.sh first.' >&2
  exit 1
fi
source install/setup.bash
/usr/bin/python3 -m pytest -q tests
