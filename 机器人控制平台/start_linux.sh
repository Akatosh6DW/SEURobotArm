#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
if ! python3 -c 'import sys; sys.exit(sys.version_info < (3, 8))'; then
    echo '需要 Python 3.8 或更新版本。' >&2
    exit 1
fi
if [ "${1:-}" = "--check-link" ]; then
    exec python3 -B -X utf8 ethercat_link.py --check
fi
# This input exercises only the offline loader and does not access the bus.
if [ ! -x ./panel_engine ] || ! ./panel_engine --preview <<< '0 0 0 0 0 0' >/dev/null; then
    echo '预编译内核无法在本机启动，尝试用本机编译器重新构建。' >&2
    bash ./build_linux.sh
fi
exec python3 -B -X utf8 panel_server.py "$@"
