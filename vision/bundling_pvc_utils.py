"""bundlingPVC 任务使用的纯几何辅助函数。"""

from __future__ import annotations

from typing import Dict, Sequence, Tuple

import numpy as np


def compute_rect_edge_centers(
    box_points: np.ndarray,
) -> Tuple[Tuple[int, int], Tuple[int, int]]:
    """根据矩形顶点计算上边缘和下边缘中心点。

    Args:
        box_points: 旋转矩形的四个顶点，形状应为 ``(4, 2)``。

    Returns:
        图像坐标系中的上边缘中心点和下边缘中心点，返回值顺序为
        ``(end_point, contact_point)``。
    """
    points = np.asarray(box_points, dtype=np.float32)
    if points.shape != (4, 2):
        raise ValueError("box_points 必须是形状为 (4, 2) 的顶点数组")

    edges = []
    for index in range(4):
        start = points[index]
        end = points[(index + 1) % 4]
        center = (start + end) / 2.0
        edges.append(center)

    edges.sort(key=lambda center: (float(center[1]), float(center[0])))
    top_center = tuple(int(round(value)) for value in edges[0])
    bottom_center = tuple(int(round(value)) for value in edges[-1])
    return top_center, bottom_center


def project_pixel_with_fixed_z(
    pixel: Tuple[int, int],
    z_value: int,
    intrinsics: Sequence[float],
) -> Dict[str, int]:
    """使用固定 z 值和深度内参将像素点投影为空间点。

    Args:
        pixel: 像素坐标 ``(u, v)``。
        z_value: 固定深度值，单位 ``mm``。
        intrinsics: 深度内参，格式为 ``[fx, 0, cx, 0, fy, cy]``。

    Returns:
        包含 ``x/y/z/u/v`` 的空间点字典。
    """
    if len(intrinsics) < 6:
        raise ValueError("intrinsics 长度不足，至少需要 6 个元素")
    if z_value <= 0:
        raise ValueError("z_value 必须大于 0")

    u, v = pixel
    fx = float(intrinsics[0])
    fy = float(intrinsics[4])
    cx = float(intrinsics[2])
    cy = float(intrinsics[5])
    if fx == 0 or fy == 0:
        raise ValueError("fx 和 fy 不能为 0")

    x_value = int(round((u - cx) * z_value / fx))
    y_value = int(round((v - cy) * z_value / fy))
    return {"x": x_value, "y": y_value, "z": int(z_value), "u": int(u), "v": int(v)}


def points_are_consistent(
    frame_a: Dict[str, Tuple[int, int]],
    frame_b: Dict[str, Tuple[int, int]],
    tolerance_px: int,
) -> bool:
    """判断两帧的上下边缘中心点是否在容差内一致。

    Args:
        frame_a: 第一帧的像素点信息，至少包含 ``end_uv`` 和 ``contact_uv``。
        frame_b: 第二帧的像素点信息，至少包含 ``end_uv`` 和 ``contact_uv``。
        tolerance_px: 像素容差阈值。

    Returns:
        若两帧的两个点都在容差内，则返回 ``True``。
    """
    if tolerance_px < 0:
        raise ValueError("tolerance_px 不能为负数")

    end_distance = np.linalg.norm(np.subtract(frame_a["end_uv"], frame_b["end_uv"]))
    contact_distance = np.linalg.norm(
        np.subtract(frame_a["contact_uv"], frame_b["contact_uv"])
    )
    return bool(end_distance <= tolerance_px and contact_distance <= tolerance_px)


def average_uv_points(points: Sequence[Tuple[int, int]]) -> Tuple[int, int]:
    """计算像素点列表的平均坐标。

    Args:
        points: 像素点序列，每个元素均为 ``(u, v)``。

    Returns:
        平均后的整数像素坐标。
    """
    if not points:
        raise ValueError("points 不能为空")

    points_array = np.asarray(points, dtype=np.float32)
    avg_u, avg_v = np.mean(points_array, axis=0)
    return int(round(avg_u)), int(round(avg_v))


def compute_target_z(
    bundle_diameter: float,
    bundle_surface_distance: float,
    pvc_radius: float,
) -> int:
    """根据布捆直径和固定常量计算 bundlingPVC 的目标 z 值。

    Args:
        bundle_diameter: 布捆直径，单位 ``mm``。
        bundle_surface_distance: 布捆到输送机的固定距离，单位 ``mm``。
        pvc_radius: PVC 管半径，单位 ``mm``。

    Returns:
        取整后的固定 ``z`` 值。
    """
    if bundle_diameter <= 0:
        raise ValueError("bundle_diameter 必须大于 0")
    target_z = bundle_surface_distance - (bundle_diameter / 2.0 + pvc_radius)
    return int(round(target_z))


def is_rect_short_edge_diameter_valid(
    short_edge_px: float,
    z_value: int,
    intrinsics: Sequence[float],
    target_diameter_mm: float,
    tolerance_mm: float,
) -> Tuple[bool, float]:
    """根据矩形短边估算物理直径，并判断是否在目标直径容差内。

    Args:
        short_edge_px: 最小外接矩形短边像素长度。
        z_value: 当前候选使用的固定 ``z`` 值。
        intrinsics: 深度内参，格式为 ``[fx, 0, cx, 0, fy, cy]``。
        target_diameter_mm: 目标 PVC 管直径，单位 ``mm``。
        tolerance_mm: 容差，单位 ``mm``。

    Returns:
        返回 ``(is_valid, diameter_mm)``，分别表示是否通过过滤和估算出的物理直径。
    """
    if short_edge_px <= 0:
        raise ValueError("short_edge_px 必须大于 0")
    if target_diameter_mm <= 0:
        raise ValueError("target_diameter_mm 必须大于 0")
    if tolerance_mm < 0:
        raise ValueError("tolerance_mm 不能为负数")
    if len(intrinsics) < 6:
        raise ValueError("intrinsics 长度不足，至少需要 6 个元素")

    fx = float(intrinsics[0])
    fy = float(intrinsics[4])
    focal_avg = (fx + fy) / 2.0
    if focal_avg <= 0:
        raise ValueError("fx 和 fy 不能同时无效")

    diameter_mm = float(short_edge_px) * float(z_value) / focal_avg
    min_diameter = float(target_diameter_mm) - float(tolerance_mm)
    max_diameter = float(target_diameter_mm) + float(tolerance_mm)
    return bool(min_diameter <= diameter_mm <= max_diameter), diameter_mm


def build_stable_point_payload(
    frames: Sequence[Dict[str, Tuple[int, int]]],
    z_value: int,
    intrinsics: Sequence[float],
) -> Dict[str, Dict[str, int]]:
    """根据多帧像素点构造最终的上下边缘空间点结构。

    Args:
        frames: 多帧像素点结果，至少包含 ``end_uv`` 和 ``contact_uv``。
        z_value: 最终投影使用的固定 ``z`` 值。
        intrinsics: 深度内参，格式为 ``[fx, 0, cx, 0, fy, cy]``。

    Returns:
        包含 ``endPoint`` 和 ``contactPoint`` 的上报结构。
    """
    if not frames:
        raise ValueError("frames 不能为空")

    end_uv = average_uv_points([frame["end_uv"] for frame in frames])
    contact_uv = average_uv_points([frame["contact_uv"] for frame in frames])
    return {
        "endPoint": project_pixel_with_fixed_z(end_uv, z_value, intrinsics),
        "contactPoint": project_pixel_with_fixed_z(contact_uv, z_value, intrinsics),
    }
