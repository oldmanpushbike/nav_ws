#!/bin/bash
# 关闭所有相关进程

echo "关闭所有 ROS 进程..."
pkill -9 -f ros 2>/dev/null || true
pkill -9 -f livox 2>/dev/null || true
pkill -9 -f fast_lio 2>/dev/null || true
pkill -9 -f rviz2 2>/dev/null || true

echo "完成！"
