import math

import numpy as np


def _polygon_area(points):
    if len(points) < 3:
        return 0.0

    x = points[:, 0]
    y = points[:, 1]
    return abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) * 0.5


def project_xyz_to_pixel(point_xyz, intr):
    """Project a 3D point back to depth-image pixel coordinates."""
    x, y, z = [float(v) for v in point_xyz]
    if z == 0:
        raise ValueError("point z must not be zero")

    fx = float(intr[0])
    fy = float(intr[4])
    cx = float(intr[2])
    cy = float(intr[5])
    px = int(x * fx / z + cx)
    py = int(y * fy / z + cy)
    return [px, py]


def clamp_endpoint_span(left_point_xyz, right_point_xyz, target_distance):
    """Clamp endpoint span to a target distance by shrinking symmetrically."""
    left_point = np.asarray(left_point_xyz, dtype=float)
    right_point = np.asarray(right_point_xyz, dtype=float)
    target_distance = float(target_distance)

    delta = right_point - left_point
    current_distance = float(np.linalg.norm(delta))
    if current_distance == 0 or current_distance <= target_distance:
        return left_point, right_point, current_distance

    center = (left_point + right_point) / 2.0
    unit = delta / current_distance
    half_target = target_distance / 2.0
    corrected_left = center - unit * half_target
    corrected_right = center + unit * half_target
    return corrected_left, corrected_right, current_distance


def make_grab_line(center_u, center_v, angle_deg, half_length):
    """Build a line passing through the grab center using the roll angle."""
    center = np.array([float(center_u), float(center_v)], dtype=float)
    rad = math.radians(float(angle_deg))
    direction = np.array([math.cos(rad), math.sin(rad)], dtype=float)
    offset = direction * float(half_length)
    return center - offset, center + offset


def select_roll_endpoints(
    contours,
    line_start,
    line_end,
    distance_threshold,
    min_contour_area=0.0,
    segment_gap_threshold=None,
):
    """Select roll endpoints from the dominant contour segment along the grab line."""
    line_start = np.asarray(line_start, dtype=float)
    line_end = np.asarray(line_end, dtype=float)
    line_vector = line_end - line_start
    line_length = float(np.linalg.norm(line_vector))
    if line_length == 0:
        raise ValueError("line_start and line_end must not be identical")

    line_norm_sq = float(np.dot(line_vector, line_vector))
    contour_ranges = []

    for contour in contours:
        points = np.asarray(contour, dtype=float).reshape(-1, 2)
        if points.size == 0:
            continue

        centroid = points.mean(axis=0)
        centroid_offset = centroid - line_start
        centroid_distance = abs(
            line_vector[0] * centroid_offset[1] - line_vector[1] * centroid_offset[0]
        ) / line_length
        if centroid_distance > distance_threshold:
            continue

        contour_area = _polygon_area(points)
        if contour_area < float(min_contour_area):
            continue

        projection_scales = np.dot(points - line_start, line_vector) / line_norm_sq
        contour_ranges.append(
            {
                "min_t": float(np.min(projection_scales)),
                "max_t": float(np.max(projection_scales)),
                "area": float(contour_area),
            }
        )

    if not contour_ranges:
        return None, None

    selected_range = None
    if segment_gap_threshold is None:
        selected_range = {
            "min_t": min(item["min_t"] for item in contour_ranges),
            "max_t": max(item["max_t"] for item in contour_ranges),
        }
    else:
        gap_threshold_t = float(segment_gap_threshold) / line_length
        contour_ranges.sort(key=lambda item: item["min_t"])
        segments = []
        current = None

        for item in contour_ranges:
            if current is None:
                current = {
                    "min_t": item["min_t"],
                    "max_t": item["max_t"],
                    "total_area": item["area"],
                }
                continue

            if item["min_t"] - current["max_t"] <= gap_threshold_t:
                current["max_t"] = max(current["max_t"], item["max_t"])
                current["total_area"] += item["area"]
            else:
                segments.append(current)
                current = {
                    "min_t": item["min_t"],
                    "max_t": item["max_t"],
                    "total_area": item["area"],
                }

        if current is not None:
            segments.append(current)

        selected_range = max(
            segments,
            key=lambda item: (item["total_area"], item["max_t"] - item["min_t"]),
        )

    left_projection = line_start + selected_range["min_t"] * line_vector
    right_projection = line_start + selected_range["max_t"] * line_vector
    return left_projection, right_projection
