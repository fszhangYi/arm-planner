#!/usr/bin/env bash
# Arm Planner (backend) — FastAPI GUI + /api on :7050
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

HOST="${HOST:-127.0.0.1}"
PORT="${PORT:-7050}"

if [[ -x "${ROOT}/../.venv/bin/python" ]]; then
  PYTHON="${ROOT}/../.venv/bin/python"
elif [[ -x "${ROOT}/.venv/bin/python" ]]; then
  PYTHON="${ROOT}/.venv/bin/python"
elif command -v python3 >/dev/null 2>&1; then
  PYTHON="$(command -v python3)"
else
  echo "[arm-planner] python3 not found" >&2
  exit 1
fi

export PYTHONPATH="${ROOT}/src${PYTHONPATH:+:$PYTHONPATH}"

echo "[arm-planner] python  $PYTHON"
echo "[arm-planner] GUI     http://${HOST}:${PORT}/"
echo "[arm-planner] Swagger http://${HOST}:${PORT}/docs"
echo "[arm-planner] API     http://${HOST}:${PORT}/api"
exec "$PYTHON" -m arm_planner web --host "$HOST" --port "$PORT" "$@"
