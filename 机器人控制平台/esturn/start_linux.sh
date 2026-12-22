#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")/.."
if [ "${1:-}" = "--check-link" ]; then
    exec bash ./start_linux.sh "$@"
fi
python3 -B -X utf8 esturn/start.py --check
if [ "${1:-}" = "--check" ]; then exit 0; fi
# Same offline loader check as v1.0. Never replace an existing lab binary.
if ! ./panel_engine --preview <<< '0 0 0 0 0 0' >/dev/null; then
    echo '原版内核离线自检未通过。请按上游使用说明检查运行环境。' >&2
    exit 1
fi
exec python3 -B -X utf8 esturn/start.py "$@"
