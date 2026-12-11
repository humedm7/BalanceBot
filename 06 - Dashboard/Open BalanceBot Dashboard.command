#!/bin/zsh
set -eu

dashboard_dir=${0:A:h}
dashboard_python="$HOME/miniconda3/envs/py313/bin/python"

if [[ ! -x "$dashboard_python" ]]; then
  dashboard_python=$(command -v python3)
fi

if curl --silent --fail --max-time 1 http://127.0.0.1:8765/api/state >/dev/null; then
  open http://127.0.0.1:8765
else
  runs_config="$HOME/Library/Application Support/BalanceBot/run-directory"
  if [[ -s "$runs_config" ]] && IFS= read -r runs_dir < "$runs_config"; then
    exec "$dashboard_python" -B "$dashboard_dir/dashboard.py" --runs "$runs_dir"
  fi
  exec "$dashboard_python" -B "$dashboard_dir/dashboard.py"
fi
