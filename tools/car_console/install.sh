#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$project_dir"
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python console/launcher.py --install-shortcut
# The repository includes web/dist; Node is needed only for frontend development.
printf '%s\n' '安装完成。运行 ./start-console，或使用应用菜单中的“小车远程工作台”。'
