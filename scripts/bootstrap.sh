#!/usr/bin/env bash
# Install only the local Python runtime and test tooling. No device startup.
set -eo pipefail
if [[ $# != 1 ]]; then
    echo "usage: bash scripts/bootstrap.sh PATH_TO_ROBOT_APPLICATION_TOOLKIT" >&2
    exit 2
fi
toolkit="$(realpath "$1")/ros2"
cd "$(dirname "$0")/.."
python3 scripts/check_toolkit.py "$toolkit"
projects=("$toolkit/robot_runtime_common" "$toolkit/robot_status_redis" "$toolkit/robot_application_toolkit" ".[dev,browser]")
if command -v uv >/dev/null; then
    if [[ ! -x .venv/bin/python ]]; then
        uv venv --python /usr/bin/python3 .venv
    fi
    uv pip install --python .venv/bin/python "${projects[@]}"
else
    if [[ ! -x .venv/bin/python ]]; then
        /usr/bin/python3 -m venv .venv
    fi
    .venv/bin/python -m pip install "${projects[@]}"
fi
