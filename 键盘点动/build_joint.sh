#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "$0")"
framework=${1:-"$HOME/桌面/第11周实验代码框架"}
"${CXX:-g++}" -std=c++11 -O2 -Wall -Wextra -isystem "$framework" \
    joint_move.cpp servo.cpp "$framework/libethercat.a" -pthread -lrt -o arm_joint
