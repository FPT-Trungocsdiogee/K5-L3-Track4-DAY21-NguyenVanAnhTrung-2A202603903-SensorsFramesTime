"""CP3 · Hệ toạ độ (slide 27–36, 40).

Ký hiệu: T_a_b (4×4) đổi toạ độ của một điểm từ hệ b sang hệ a: p_a = R·p_b + t.
{W} thế giới, {B} đế robot (x ra trước, y sang trái, z lên), {L} LiDAR, {C} camera (optical).
"""
from __future__ import annotations

import numpy as np


def make_T(R, t) -> np.ndarray:
    """Ghép R (3×3) và t (3,) thành T (4×4), hàng cuối [0 0 0 1]."""
    T = np.eye(4)                               # start from identity: last row is [0 0 0 1]
    T[:3, :3] = np.asarray(R, float)            # top-left 3x3 = rotation
    T[:3, 3] = np.asarray(t, float).reshape(3)  # top-right column = translation
    return T


def rot_z(psi) -> np.ndarray:
    """Ma trận xoay 3×3 quanh trục z một góc psi (rad), chiều dương ngược kim đồng hồ nhìn từ trên.

    Ví dụ (slide 30): rot_z(pi/2) @ (2, 0, 0) = (0, 2, 0).
    """
    c, s = np.cos(psi), np.sin(psi)                                 # cos / sin of yaw angle
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])   # CCW rotation about z


def inv_T(T) -> np.ndarray:
    """Nghịch đảo phép biến đổi cứng bằng công thức [Rᵀ, −Rᵀt] (slide 34). Không dùng np.linalg.inv."""
    T = np.asarray(T, float)            # rigid transform (4x4)
    Rt = T[:3, :3].T                    # inverse of a rotation is its transpose
    return make_T(Rt, -Rt @ T[:3, 3])   # inverse = [R^T, -R^T t]


def lidar_to_camera_T(T_B_L, T_B_C) -> np.ndarray:
    """ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L: đưa điểm từ {L} sang {C} (slide 36). Dùng chain() và inv_T().

    Ví dụ: với calib của lab, ᴸp = (6; −1; −0,6) → ᶜp = (1; 0,3; 5,7).
    """
    return chain(inv_T(T_B_C), T_B_L)   # L -> B (T_B_L, applied first), then B -> C (inv of T_B_C)


# ---------------------------------------------------------------- cho sẵn
def chain(*Ts) -> np.ndarray:
    """Nhân các phép biến đổi theo đúng thứ tự truyền vào: chain(A, B, C) = A @ B @ C (slide 33). (cho sẵn)"""
    out = np.eye(4)
    for T in Ts:
        out = out @ np.asarray(T, float)    # B2 fix: right-multiply so chain(A, B) = A @ B (was T @ out)
    return out


def transform(T, P) -> np.ndarray:
    """Áp T (4×4) lên các điểm P (N, 3). (cho sẵn)"""
    P = np.atleast_2d(np.asarray(P, float))
    T = np.asarray(T, float)
    return P @ T[:3, :3].T + T[:3, 3]


def R_B_from_C() -> np.ndarray:
    """Ma trận xoay đổi trục {C} optical → {B} body (slide 29): x_B = z_C, y_B = −x_C, z_B = −y_C. (cho sẵn)"""
    # rows: x_B = z_C, y_B = -x_C (B3 fix: was +x_C, which also gave det = -1), z_B = -y_C
    return np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
