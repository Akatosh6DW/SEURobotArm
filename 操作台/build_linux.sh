#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
framework=${1:-"$HOME/桌面/第11周实验代码框架"}
jog=.
if [ ! -f ./cartesian.cpp ]; then jog=../键盘点动; fi
if [ ! -r "$framework/general_6s.cpp" ] || [ ! -r "$framework/libethercat.a" ]; then
    echo "请指定实验二已验证的第 11 周框架目录：bash build_linux.sh /path/to/framework" >&2
    exit 1
fi
tmp=$(mktemp ./panel_build.XXXXXXXX)
trap 'rm -f -- "$tmp"' EXIT
"${CXX:-g++}" -std=c++11 -O2 -Wall -Wextra -I"$jog" -isystem "$framework" \
    panel_engine.cpp panel_bus.cpp "$jog/cartesian.cpp" "$framework/axis.cpp" \
    "$framework/general_6s.cpp" "$framework/libethercat.a" -pthread -lrt -o "$tmp"
chmod 755 "$tmp"
mv -f -- "$tmp" panel_engine
