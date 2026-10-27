#!/usr/bin/env python3
"""
PCD 可视化对比脚本
功能: 可视化原始 PCD 和处理后的 PCD
"""

import sys
import numpy as np
import open3d as o3d


def view_single(pcd_path, title="Point Cloud"):
    """可视化单个 PCD"""
    print(f"加载: {pcd_path}")
    pcd = o3d.io.read_point_cloud(pcd_path)
    points = np.asarray(pcd.points)
    print(f"点数: {len(points)}")
    print(f"X 范围: {points[:, 0].min():.2f} ~ {points[:, 0].max():.2f}")
    print(f"Y 范围: {points[:, 1].min():.2f} ~ {points[:, 1].max():.2f}")
    print(f"Z 范围: {points[:, 2].min():.2f} ~ {points[:, 2].max():.2f}")

    # 用 Z 高度上色
    colors = np.zeros((len(points), 3))
    z_norm = (points[:, 2] - points[:, 2].min()) / (points[:, 2].max() - points[:, 2].min() + 1e-6)
    colors[:, 0] = 1.0 - z_norm  # 红
    colors[:, 1] = z_norm        # 绿
    colors[:, 2] = 0.2           # 蓝
    pcd.colors = o3d.utility.Vector3dVector(colors)

    print(f"\n打开可视化窗口...")
    print("操作: 鼠标左键旋转,右键平移,滚轮缩放")
    o3d.visualization.draw_geometries([pcd], window_name=title, width=1280, height=800)


def view_compare(pcd1_path, pcd2_path):
    """对比两个 PCD"""
    print("=== 加载原始 PCD ===")
    pcd1 = o3d.io.read_point_cloud(pcd1_path)
    points1 = np.asarray(pcd1.points)
    print(f"点数: {len(points1)}")

    print("\n=== 加载处理后 PCD ===")
    pcd2 = o3d.io.read_point_cloud(pcd2_path)
    points2 = np.asarray(pcd2.points)
    print(f"点数: {len(points2)}")

    # 颜色: 红色=原始,绿色=处理后
    colors1 = np.zeros((len(points1), 3))
    colors1[:, 0] = 1.0  # 红
    pcd1.colors = o3d.utility.Vector3dVector(colors1)

    colors2 = np.zeros((len(points2), 3))
    colors2[:, 1] = 1.0  # 绿
    pcd2.colors = o3d.utility.Vector3dVector(colors2)

    # 平移两个点云便于对比
    pcd2_translate = pcd2.translate([0, 0, 0])

    print(f"\n打开对比窗口...")
    print("红色=原始,绿色=处理后")
    o3d.visualization.draw_geometries(
        [pcd1, pcd2_translate],
        window_name="对比: 红色=原始, 绿色=处理后",
        width=1280, height=800
    )


def view_topdown(pcd_path, title="Top View"):
    """俯视图"""
    pcd = o3d.io.read_point_cloud(pcd_path)
    points = np.asarray(pcd.points)
    print(f"点数: {len(points)}")

    # 用高度上色
    colors = np.zeros((len(points), 3))
    z_norm = (points[:, 2] - points[:, 2].min()) / (points[:, 2].max() - points[:, 2].min() + 1e-6)
    colors[:, 0] = 1.0 - z_norm
    colors[:, 1] = z_norm
    colors[:, 2] = 0.2
    pcd.colors = o3d.utility.Vector3dVector(colors)

    # 创建俯视图
    def custom_view(vis):
        ctr = vis.get_view_control()
        ctr.set_front([0, -1, 0.3])  # 从南往北看
        ctr.set_lookat([0, 0, 0])
        ctr.set_up([0, 0, 1])
        ctr.set_zoom(0.5)
        return False

    print(f"\n打开俯视图...")
    o3d.visualization.draw_geometries_with_animation_callback(
        [pcd], custom_view, window_name=title, width=1280, height=800
    )


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("用法:")
        print("  1. 查看单个 PCD:")
        print("     python3 view_pcd.py single <pcd_file>")
        print("")
        print("  2. 对比两个 PCD:")
        print("     python3 view_pcd.py compare <pcd1> <pcd2>")
        print("")
        print("  3. 俯视图:")
        print("     python3 view_pcd.py top <pcd_file>")
        sys.exit(1)

    mode = sys.argv[1]

    if mode == "single":
        view_single(sys.argv[2])
    elif mode == "compare":
        view_compare(sys.argv[2], sys.argv[3])
    elif mode == "top":
        view_topdown(sys.argv[2])
    else:
        print(f"未知模式: {mode}")
        sys.exit(1)
