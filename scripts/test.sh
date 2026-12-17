#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python_bin="${DOBOT_CONTROL_PYTHON:-.venv/bin/python}"
if [[ ! -x "$python_bin" && -z "${DOBOT_CONTROL_PYTHON:-}" ]]; then
    python_bin=python3
fi
"$python_bin" -m pytest -q tests/test_*.py "$@"
