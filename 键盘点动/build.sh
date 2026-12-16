#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
framework=${1:-"$HOME/桌面/第11周实验代码框架"}
if ! [ -r "$framework/general_6s.cpp" ]; then
    echo "用法：bash build.sh [实验二成功版第11周实验代码框架目录]" >&2
    exit 1
fi
"${CXX:-g++}" -std=c++11 -O2 -Wall -Wextra -isystem "$framework" \
    keyboard_jog.cpp cartesian.cpp servo.cpp "$framework/axis.cpp" "$framework/general_6s.cpp" \
    "$framework/libethercat.a" -pthread -lrt -o arm_jog
