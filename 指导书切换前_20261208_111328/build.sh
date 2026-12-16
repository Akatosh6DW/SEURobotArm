#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
framework=${1:-"$HOME/桌面/第11周实验代码框架"}
for file in ecrt.h libethercat.a; do
    if [[ ! -r "$framework/$file" ]]; then
        printf '框架文件不可读：%s/%s\n用法：bash build.sh [第11周框架目录]\n' "$framework" "$file" >&2
        exit 1
    fi
done
"${CXX:-g++}" -std=c++11 -O2 -Wall -Wextra -Wpedantic \
    -I"$framework" lab3_io.cpp lab3_bus.cpp "$framework/libethercat.a" \
    -pthread -lrt -o lab3_io
printf '已编译 %s/lab3_io\n' "$PWD"
