#!/usr/bin/env bash
# 从工作空间源码目录调用，不修改驱动环境。
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ws="$(cd "$here/../../.." && pwd)"
deps="$ws/.deps/opt/ros/humble/lib/python3.10/site-packages"
if [[ -d "$deps/pinocchio" ]]; then
  export PYTHONPATH="$deps${PYTHONPATH:+:$PYTHONPATH}"
fi
exec /usr/bin/python3 -B "$here/identify_gravity.py" "$@"
