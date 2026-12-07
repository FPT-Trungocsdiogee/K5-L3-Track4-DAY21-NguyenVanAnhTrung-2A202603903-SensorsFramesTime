"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn)"""
    u = np.atleast_1d(np.asarray(uv, float))[:, 0]   # pixel u (cols)
    v = np.atleast_1d(np.asarray(uv, float))[:, 1]   # pixel v (rows)
    cx = K[0, 2]                                      # principal point x
    cy = K[1, 2]                                      # principal point y
    fx = K[0, 0]                                      # focal length x
    fy = K[1, 1]                                      # focal length y
    x = (u - cx) / fx      # x = (u - cx) / fx
    y = (v - cy) / fy      # y = (v - cy) / fy
    return np.column_stack([x, y]) # return (N, 2) array of normalized coordinates


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả (uv, valid): uv (N, 2) là toạ độ pixel; valid (N,) kiểu bool, bằng True khi Z > 0.
    Điểm không hợp lệ (Z ≤ 0) có uv = NaN.
    Ví dụ (slide 19): K có f = 800, (cx, cy) = (640, 360); (1; 0,5; 10) → (720; 400).
    """
    fx = K[0, 0]                                     # focal length x
    fy = K[1, 1]                                     # focal length y
    cx = K[0, 2]                                     # principal point x
    cy = K[1, 2]                                     # principal point y
    P = np.atleast_2d(np.asarray(P_C, float))       # points (N, 3) in camera frame
    Z = P[:, 2]                                     # depth along optical axis
    valid = Z > 0                                   # only points in front of the camera project
    uv = np.full((P.shape[0], 2), np.nan)           # invalid points stay NaN
    Zv = Z[valid]                                   # depths of valid points (avoid divide by 0)
    uv[valid, 0] = fx * P[valid, 0] / Zv + cx   # u = fx * X/Z + cx
    uv[valid, 1] = fy * P[valid, 1] / Zv + cy   # v = fy * Y/Z + cy
    return uv, valid


def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}. Dùng normalize().

    Ví dụ: (720; 400) với Z = 10 → (1; 0,5; 10).
    """
    xy = normalize(K, uv)                                       # pixel -> normalized (X/Z, Y/Z)
    Z = np.broadcast_to(np.asarray(Z, float), (xy.shape[0],))   # allow scalar or per-point depth
    return np.column_stack([xy[:, 0] * Z, xy[:, 1] * Z, Z])     # scale by depth: (x*Z, y*Z, Z)


def ray(K, uv) -> np.ndarray:
    """Tia đơn vị (N, 3) qua tâm chiếu và pixel (slide 21). Dùng normalize().

    Ví dụ: (720; 400) → hướng (0,1; 0,05; 1) chuẩn hoá. Mọi điểm 3D chiếu vào cùng một pixel đều nằm trên tia này.
    """
    xy = normalize(K, uv)                                   # pixel -> normalized coordinates
    d = np.column_stack([xy, np.ones(xy.shape[0])])         # direction (x, y, 1) = point at Z = 1
    return d / np.linalg.norm(d, axis=1, keepdims=True)     # scale to unit length


def depth_from_ground(K, v, h) -> np.ndarray:
    """Độ sâu Z (m) của điểm chạm đất ở hàng pixel v, camera cao h (m), trục quang song song mặt đất (slide 22).

    Z = fy·h / (v − cy). NaN khi v ≤ cy (điểm ở trên đường chân trời).
    Ví dụ: h = 0,6; v = 400 → 12 m; v = 440 → 6 m.
    """
    fy = K[1, 1]                                 # focal length y
    cy = K[1, 2]                                 # principal point y
    v = np.atleast_1d(np.asarray(v, float))     # pixel rows of ground contact points
    dv = v - cy                            # rows below the horizon line (cy)
    Z = np.full(v.shape, np.nan)                # NaN for rows at/above the horizon
    ok = dv > 0                                 # only rays pointing down hit the ground
    Z[ok] = fy * h / dv[ok]                # similar triangles: Z = fy * h / (v - cy)
    return Z


def reprojection_rmse(uv, uv_hat) -> float:
    """Sai số tái chiếu e = sqrt(mean ‖u_i − û_i‖²) (px), bỏ qua cặp có NaN (slide 25).

    Ví dụ: độ lệch 0,3; 0,4; 0,5 px → 0,41 px.
    """
    uv = np.atleast_2d(np.asarray(uv, float))           # measured pixels (N, 2)
    uv_hat = np.atleast_2d(np.asarray(uv_hat, float))   # predicted pixels (N, 2)
    d2 = np.sum((uv - uv_hat) ** 2, axis=1)             # squared pixel distance per pair
    d2 = d2[np.isfinite(d2)]                            # drop pairs containing NaN
    return float(np.sqrt(np.mean(d2))) if d2.size else float("nan")   # root of mean squared error


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
