"""Minimal SO(3) utilities for metrics, plotting, and rendering.

The rotation metric of [Ticozzi2026, Table II] is `Rot3::between(R_est, R_gt).axisAngle().second`,
that is the norm of `SO3::Logmap` of $\\hat R^\\top R$. The GT rotations are orthonormal only to the
accuracy of the ODE integration, so different angle formulas disagree at the 1e-12 rad level, and
the two GTSAM builds of crest compute `SO3::Logmap` differently:

- `"4.3.0"` (default setup, conda-forge GTSAM 4.3.0, gtsam/geometry/SO3.cpp): unnormalized
  quaternion by Shepperd's method, $\\theta = 2\\,\\mathrm{atan2}(\\|v\\|, w)$ split into atan halves;
- `"d48b1fc"` (published setup, GTSAM commit d48b1fc, version string 4.3a0): $\\theta = \\arccos((\\mathrm{tr}\\,R - 1)/2)$
  with a Taylor expansion near the identity and a separate branch near $\\theta = \\pi$.

Both are restated expression by expression, so that a Python recomputation agrees with the C++
metrics to about 1e-15 rad.
"""

from __future__ import annotations

import math
from typing import Literal

import numpy as np

Variant = Literal["4.3.0", "d48b1fc"]


def variant_of_gtsam(version_string: str) -> Variant:
    """Logmap variant of a GTSAM version string as reported by crest_info."""
    if version_string == "4.3.0":
        return "4.3.0"
    if version_string == "4.3a0":
        return "d48b1fc"
    raise ValueError(f"no SO3::Logmap restatement for GTSAM {version_string!r}")


def from_colmajor(r9: np.ndarray) -> np.ndarray:
    """(..., 9) column-major rotation entries (formats a, d, e) to (..., 3, 3) matrices."""
    a = np.asarray(r9, dtype=float)
    return a.reshape(a.shape[:-1] + (3, 3)).swapaxes(-1, -2)


def _logmap_430(R: np.ndarray) -> np.ndarray:
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        w = 1.0 + tr
        v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    else:
        if R[2, 2] > R[1, 1] and R[2, 2] > R[0, 0]:
            r = math.sqrt(1.0 + 2.0 * R[2, 2] - tr); ir = 1.0 / r
            v = np.array([(R[0, 2] + R[2, 0]) * ir, (R[1, 2] + R[2, 1]) * ir, r]); w = (R[1, 0] - R[0, 1]) * ir
        elif R[1, 1] > R[0, 0]:
            r = math.sqrt(1.0 + 2.0 * R[1, 1] - tr); ir = 1.0 / r
            v = np.array([(R[0, 1] + R[1, 0]) * ir, r, (R[2, 1] + R[1, 2]) * ir]); w = (R[0, 2] - R[2, 0]) * ir
        else:
            r = math.sqrt(1.0 + 2.0 * R[0, 0] - tr); ir = 1.0 / r
            v = np.array([r, (R[1, 0] + R[0, 1]) * ir, (R[2, 0] + R[0, 2]) * ir]); w = (R[2, 1] - R[1, 2]) * ir
        if w < 0.0:
            w, v = -w, -v
    n = math.sqrt(float(v @ v))
    if n == 0.0:
        return np.zeros(3)
    theta = 2.0 * math.atan(n / w) if w > n else math.pi - 2.0 * math.atan(w / n)
    return (theta / n) * v


def _logmap_d48b1fc(R: np.ndarray) -> np.ndarray:
    R11, R12, R13 = R[0, 0], R[0, 1], R[0, 2]
    R21, R22, R23 = R[1, 0], R[1, 1], R[1, 2]
    R31, R32, R33 = R[2, 0], R[2, 1], R[2, 2]
    tr = R11 + R22 + R33
    if tr + 1.0 < 1e-3:
        if R33 > R22 and R33 > R11:
            W, Q1, Q2, Q3 = R21 - R12, 2.0 + 2.0 * R33, R31 + R13, R23 + R32
            order = (1, 2, 0)   # Vector3(Q2, Q3, Q1)
        elif R22 > R11:
            W, Q1, Q2, Q3 = R13 - R31, 2.0 + 2.0 * R22, R23 + R32, R12 + R21
            order = (2, 0, 1)   # Vector3(Q3, Q1, Q2)
        else:
            W, Q1, Q2, Q3 = R32 - R23, 2.0 + 2.0 * R11, R12 + R21, R31 + R13
            order = (0, 1, 2)   # Vector3(Q1, Q2, Q3)
        r = math.sqrt(Q1)
        one_over_r = 1 / r
        norm = math.sqrt(Q1 * Q1 + Q2 * Q2 + Q3 * Q3 + W * W)
        sgn_w = -1.0 if W < 0 else 1.0
        mag = math.pi - (2 * sgn_w * W) / norm
        scale = 0.5 * one_over_r * mag
        q = (Q1, Q2, Q3)
        return sgn_w * scale * np.array([q[i] for i in order])
    tr_3 = tr - 3.0
    if tr_3 < -1e-6:
        theta = math.acos((tr - 1.0) / 2.0)
        magnitude = theta / (2.0 * math.sin(theta))
    else:
        magnitude = 0.5 - tr_3 / 12.0 + tr_3 * tr_3 / 60.0
    return magnitude * np.array([R32 - R23, R13 - R31, R21 - R12])


def logmap(R: np.ndarray, variant: Variant = "4.3.0") -> np.ndarray:
    """SO3::Logmap of a 3x3 matrix, restated from the GTSAM build named by `variant`."""
    R = np.asarray(R, dtype=float)
    return _logmap_430(R) if variant == "4.3.0" else _logmap_d48b1fc(R)


def rotation_error(R_est: np.ndarray, R_gt: np.ndarray, variant: Variant = "4.3.0") -> float:
    """$\\|\\mathrm{Log}(\\hat R^\\top R)\\|$ (rad), the rotation metric of [Ticozzi2026, Table II]."""
    return float(np.linalg.norm(logmap(np.asarray(R_est).T @ np.asarray(R_gt), variant)))


def tip_direction_error(R_tip: np.ndarray, d: np.ndarray) -> float:
    """$\\mathrm{atan2}(\\|\\hat t \\times d\\|, \\hat t \\cdot d)$ with $\\hat t = \\hat R(L) e_3$ (rad)."""
    t = np.asarray(R_tip, dtype=float)[:, 2]
    d = np.asarray(d, dtype=float)
    return math.atan2(float(np.linalg.norm(np.cross(t, d))), float(t @ d))


def expmap(omega: np.ndarray) -> np.ndarray:
    """Rodrigues' formula (for plotting and tests; not used by any metric)."""
    w = np.asarray(omega, dtype=float)
    th = float(np.linalg.norm(w))
    K = np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])
    if th < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1.0 - math.cos(th)) / th ** 2 * (K @ K)
