#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
framework=${1:-./framework}
if [ ! -d "$framework" ] && [ "$#" -eq 0 ]; then framework=..; fi
for dep in eigen/Eigen/Geometry libethercat.a ecrt.h; do
    if [ ! -f "$framework/$dep" ]; then
        echo "缺少 $framework/$dep，请传入实验机课程框架路径。" >&2
        exit 1
    fi
done
tmp=$(mktemp ./engine.XXXXXXXX)
trap 'rm -f -- "$tmp"' EXIT
"${CXX:-g++}" -std=c++11 -O2 -Wall -Wextra -isystem "$framework/eigen" -isystem "$framework" \
  panel_engine.cpp motion.cpp panel_bus.cpp "$framework/libethercat.a" -pthread -lrt -o "$tmp"
chmod 755 "$tmp"
mv -f -- "$tmp" panel_engine
echo 'panel_engine 编译完成'
