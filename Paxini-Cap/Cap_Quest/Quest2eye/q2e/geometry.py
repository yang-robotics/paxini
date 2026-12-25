"""SE(3), quaternion and eye-in-hand (AX = XB) helpers for Quest2eye.

Conventions
-----------
* ``T_A_B`` maps coordinates expressed in frame B to frame A:
  ``p_A = R_A_B @ p_B + t_A_B``.
* Quaternions are ``xyzw`` (the order used by xrobotoolkit_sdk and data.h5).
* XRoboToolKit pose convention (validated empirically on the real device):
  the raw ``x, y, z, qx, qy, qz, qw`` numbers are used **directly** as a
  right-handed rigid transform:

  ``T = [[R(qx, qy, qz, qw), [x, y, z]], [0, 0, 0, 1]]``

  with the standard quaternion-to-matrix formula.  Do **not** flip Y (an
  earlier version assumed a Unity left-handed chart and conjugated the pose
  by ``diag(1,-1,1,1)``; on real data that matched the rotations but mirrored
  the translations, producing 136 mm hand-eye translation residuals, while
  the direct raw convention gives ~3 mm residual and a physically plausible
  ~12 cm camera-to-controller mount).
"""

from __future__ import annotations

import math
from typing import Any, Sequence

import numpy as np

# cv2.calibrateHandEye methods, in preference order for initial guesses.
HAND_EYE_METHODS = ("PARK", "TSAI", "HORAUD", "ANDREFF", "DANIILIDIS")


# ---------------------------------------------------------------------------
# quaternion / rotation helpers
# ---------------------------------------------------------------------------


def normalize_quat_xyzw(q: Sequence[float]) -> np.ndarray:
    arr = np.asarray(q, dtype=np.float64).reshape(-1)
    if arr.shape != (4,):
        raise ValueError(f"expected a 4-element xyzw quaternion, got shape {arr.shape}")
    norm = float(np.linalg.norm(arr))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("quaternion has zero or non-finite norm")
    return arr / norm


def quat_xyzw_to_rot(q: Sequence[float]) -> np.ndarray:
    """Hamilton quaternion (xyzw) -> 3x3 rotation matrix."""
    x, y, z, w = normalize_quat_xyzw(q)
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def rot_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix -> unit quaternion xyzw (Shepperd's method).

    The sign is canonicalised: ``w >= 0`` (and for a 180-degree rotation, the
    first non-zero vector component is positive).
    """
    R = np.asarray(R, dtype=np.float64)
    if R.shape != (3, 3):
        raise ValueError(f"expected a 3x3 rotation, got shape {R.shape}")
    trace = float(np.trace(R))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(0.0, 1.0 + R[1, 1] - R[0, 0] - R[2, 2])) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(max(0.0, 1.0 + R[2, 2] - R[0, 0] - R[1, 1])) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    q /= np.linalg.norm(q)
    # canonical sign
    if q[3] < 0.0:
        q = -q
    elif abs(q[3]) < 1e-12:
        for value in q[:3]:
            if abs(value) > 1e-12:
                if value < 0.0:
                    q = -q
                break
    return q


def _skew(v: np.ndarray) -> np.ndarray:
    return np.array(
        [
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0],
        ],
        dtype=np.float64,
    )


def rotvec_to_rot(v: Sequence[float]) -> np.ndarray:
    """Axis-angle vector -> rotation matrix (Rodrigues)."""
    vec = np.asarray(v, dtype=np.float64).reshape(3)
    theta = float(np.linalg.norm(vec))
    K = _skew(vec)
    if theta < 1e-9:
        # exp(K) with K built from the unnormalised vector is exact to O(theta^3)
        return np.eye(3) + K + 0.5 * (K @ K)
    K /= theta
    return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def rot_to_rotvec(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> axis-angle vector (norm = angle in radians)."""
    R = np.asarray(R, dtype=np.float64)
    cos_theta = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    theta = math.acos(cos_theta)
    if theta < 1e-7:
        # near identity: rotvec ~= vee(R - R^T) / 2
        return 0.5 * np.array(
            [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
            dtype=np.float64,
        )
    if abs(theta - math.pi) < 1e-4:
        # near pi: use the symmetric part to recover the axis reliably.
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.maximum(np.diag(A), 0.0))
        # fix signs using off-diagonal terms
        idx = int(np.argmax(axis))
        if axis[idx] < 1e-9:
            return np.zeros(3, dtype=np.float64)
        if axis[idx] > 0:
            for j in range(3):
                if j != idx and A[idx, j] < 0.0:
                    axis[j] = -axis[j]
        axis /= np.linalg.norm(axis)
        return axis * theta
    skew_part = np.array(
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]],
        dtype=np.float64,
    )
    return skew_part * (theta / (2.0 * math.sin(theta)))


def rotation_angle_deg(R: np.ndarray) -> float:
    cos_theta = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    return math.degrees(math.acos(cos_theta))


def rotation_error_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    return rotation_angle_deg(np.asarray(Ra).T @ np.asarray(Rb))


# ---------------------------------------------------------------------------
# homogeneous transforms
# ---------------------------------------------------------------------------


def make_transform(R: np.ndarray | None = None, t: Sequence[float] | None = None) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=np.float64)
    if t is not None:
        T[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return T


def pose_to_matrix(p: Sequence[float], q_xyzw: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_xyzw_to_rot(q_xyzw)
    T[:3, 3] = np.asarray(p, dtype=np.float64).reshape(3)
    return T


def pose7_to_matrix(pose_xyzw: Sequence[float]) -> np.ndarray:
    """Raw 7-vector (x, y, z, qx, qy, qz, qw) -> 4x4 transform (no frame change)."""
    values = np.asarray(pose_xyzw, dtype=np.float64).reshape(-1)
    if values.shape != (7,) or not np.all(np.isfinite(values)):
        raise ValueError(f"expected 7 finite pose values, got {pose_xyzw!r}")
    return pose_to_matrix(values[:3], values[3:7])


def matrix_to_pose(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    T = np.asarray(T, dtype=np.float64)
    return T[:3, 3].copy(), rot_to_quat_xyzw(T[:3, :3])


def invert_transform(T: np.ndarray) -> np.ndarray:
    T = np.asarray(T, dtype=np.float64)
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = R.T
    out[:3, 3] = -(R.T @ t)
    return out


def transform_points(T: np.ndarray, points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64)
    return pts @ np.asarray(T, dtype=np.float64)[:3, :3].T + T[:3, 3]


def is_valid_pose7(pose: Any, min_quat_norm: float = 0.5) -> bool:
    """True when ``pose`` is 7 finite numbers with a plausible unit quaternion."""
    if not isinstance(pose, (list, tuple)) or len(pose) < 7:
        return False
    try:
        values = [float(v) for v in pose[:7]]
    except (TypeError, ValueError):
        return False
    if not all(math.isfinite(v) for v in values):
        return False
    return math.sqrt(sum(v * v for v in values[3:7])) > min_quat_norm


# ---------------------------------------------------------------------------
# XRoboToolKit SDK pose (x, y, z, qx, qy, qz, qw) -> 4x4 transform
# ---------------------------------------------------------------------------


def quest_pose7_to_matrix(pose_xyzw: Sequence[float]) -> np.ndarray:
    """Raw SDK pose -> 4x4 transform, used directly (no axis flip).

    ``p = (x, y, z)`` and ``R = matrix(qx, qy, qz, qw)`` via the standard
    quaternion-to-rotation formula.  Real-device hand-eye calibration shows
    this convention is self-consistent with OpenCV camera poses; flipping Y
    breaks translation consistency (see module docstring).
    """
    values = np.asarray(pose_xyzw, dtype=np.float64).reshape(-1)
    if values.shape != (7,) or not np.all(np.isfinite(values)):
        raise ValueError(f"expected 7 finite pose values, got {pose_xyzw!r}")
    return pose_to_matrix(values[:3], normalize_quat_xyzw(values[3:7]))


# ---------------------------------------------------------------------------
# rotation averaging and board-pose consistency
# ---------------------------------------------------------------------------


def mean_transform(transforms: Sequence[np.ndarray]) -> np.ndarray:
    """Average rotation (quaternion mean with sign alignment) + mean translation."""
    transforms = [np.asarray(T, dtype=np.float64) for T in transforms]
    if not transforms:
        raise ValueError("cannot average an empty transform list")
    quats = []
    ref = rot_to_quat_xyzw(transforms[0][:3, :3])
    acc = np.zeros(4, dtype=np.float64)
    for T in transforms:
        q = rot_to_quat_xyzw(T[:3, :3])
        if float(np.dot(q, ref)) < 0.0:
            q = -q
        quats.append(q)
        acc += q
    norm = float(np.linalg.norm(acc))
    if norm < 1e-9:
        mean_R = transforms[0][:3, :3].copy()
    else:
        mean_R = quat_xyzw_to_rot(acc / norm)
    mean_t = np.mean([T[:3, 3] for T in transforms], axis=0)
    return make_transform(mean_R, mean_t)


def board_world_poses(
    X_quest_cam: np.ndarray,
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
) -> list[np.ndarray]:
    """Return ``Q_i @ X @ C_i`` for every sample (board pose in Quest origin)."""
    return [
        Q @ X_quest_cam @ C
        for Q, C in zip(quest_poses, board_in_cam)
    ]


def pose_spread(
    X_quest_cam: np.ndarray,
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
) -> dict[str, Any]:
    """Consistency residuals of the implied fixed-board pose across samples.

    ``X_quest_cam`` is the camera-to-Quest transform (OpenCV's cam2gripper):
    ``p_quest = X @ p_cam``.  Each sample implies a board pose in the Quest
    origin, ``W_i = Q_i @ X @ C_i``; with a fixed board in a rigid setup all
    ``W_i`` should coincide.  Residuals are measured at the board origin.
    """
    W = board_world_poses(X_quest_cam, quest_poses, board_in_cam)
    mean_W = mean_transform(W)
    Rm = mean_W[:3, :3]
    tm = mean_W[:3, 3]
    per_sample = []
    rot_sq = 0.0
    trans_sq = 0.0
    for index, Wi in enumerate(W):
        rot_deg = rotation_error_deg(Rm, Wi[:3, :3])
        trans_mm = float(np.linalg.norm(Wi[:3, 3] - tm) * 1000.0)
        rot_sq += rot_deg * rot_deg
        trans_sq += trans_mm * trans_mm
        per_sample.append(
            {
                "index": index,
                "rotation_deg": rot_deg,
                "translation_mm": trans_mm,
            }
        )
    n = len(W)
    return {
        "reference_board_pose": mean_W,
        "per_sample": per_sample,
        "rms_rotation_deg": math.sqrt(rot_sq / n),
        "rms_translation_mm": math.sqrt(trans_sq / n),
        "max_rotation_deg": max(item["rotation_deg"] for item in per_sample),
        "max_translation_mm": max(item["translation_mm"] for item in per_sample),
    }


def _spread_cost(spread: dict[str, Any], translation_scale_m: float = 0.1) -> float:
    """Scalar objective used to rank initial guesses (rotation in rad, t scaled)."""
    total = 0.0
    scale_mm = translation_scale_m * 1000.0
    for item in spread["per_sample"]:
        rot_rad = math.radians(item["rotation_deg"])
        total += rot_rad * rot_rad + (item["translation_mm"] / scale_mm) ** 2
    return total


# ---------------------------------------------------------------------------
# AX = XB: OpenCV initial solvers + Levenberg-Marquardt refinement
# ---------------------------------------------------------------------------


def solve_hand_eye_methods(
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
    methods: Sequence[str] = HAND_EYE_METHODS,
) -> dict[str, dict[str, Any]]:
    """Run OpenCV's hand-eye solvers.

    Inputs are ``Q_i = T_origin_quest`` (gripper2base) and
    ``C_i = T_cam_board`` (target2cam).  OpenCV returns
    ``X = T_quest_cam`` with ``p_quest = X @ p_cam`` (cam2gripper), which is
    the transform used everywhere in this package to build
    ``T_origin_board = Q_i @ X @ C_i``.
    """
    import cv2  # imported lazily so the pure-geometry parts work without cv2

    if len(quest_poses) < 3:
        raise ValueError("hand-eye calibration needs at least 3 samples")
    if len(quest_poses) != len(board_in_cam):
        raise ValueError("quest_poses and board_in_cam must have the same length")

    R_g2b = [np.asarray(Q[:3, :3], dtype=np.float64) for Q in quest_poses]
    t_g2b = [np.asarray(Q[:3, 3], dtype=np.float64).reshape(3, 1) for Q in quest_poses]
    R_t2c = [np.asarray(C[:3, :3], dtype=np.float64) for C in board_in_cam]
    t_t2c = [np.asarray(C[:3, 3], dtype=np.float64).reshape(3, 1) for C in board_in_cam]

    results: dict[str, dict[str, Any]] = {}
    for name in methods:
        flag = getattr(cv2, f"CALIB_HAND_EYE_{name}", None)
        if flag is None:
            results[name] = {"ok": False, "error": "method not available in this OpenCV"}
            continue
        try:
            R_c2g, t_c2g = cv2.calibrateHandEye(
                R_g2b, t_g2b, R_t2c, t_t2c, method=flag
            )
            X = make_transform(R_c2g, np.asarray(t_c2g, dtype=np.float64).reshape(3))
        except Exception as exc:  # pragma: no cover - depends on cv2 build/data
            results[name] = {"ok": False, "error": str(exc)}
            continue
        spread = pose_spread(X, quest_poses, board_in_cam)
        results[name] = {
            "ok": True,
            "X": X,
            "cost": _spread_cost(spread),
            "rms_rotation_deg": spread["rms_rotation_deg"],
            "rms_translation_mm": spread["rms_translation_mm"],
        }
    return results


def _residual_vector(
    x: np.ndarray,
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
    translation_scale_m: float,
) -> np.ndarray:
    X = make_transform(rotvec_to_rot(x[:3]), x[3:6])
    W = board_world_poses(X, quest_poses, board_in_cam)
    mean_W = mean_transform(W)
    Rm = mean_W[:3, :3]
    tm = mean_W[:3, 3]
    parts = []
    for Wi in W:
        parts.append(rot_to_rotvec(Rm.T @ Wi[:3, :3]))
        parts.append((Wi[:3, 3] - tm) / translation_scale_m)
    return np.concatenate(parts)


def refine_hand_eye(
    X0: np.ndarray,
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
    translation_scale_m: float = 0.1,
    max_iter: int = 80,
    tol: float = 1e-10,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Levenberg-Marquardt refinement of ``X = T_quest_cam``.

    Minimises the spread of the implied fixed-board pose ``W_i = Q_i X C_i``
    (rotation in radians, translation divided by ``translation_scale_m``) with
    a finite-difference Jacobian on the 6-DOF parameterisation
    ``(rotvec, translation)``.
    """
    rvec0 = rot_to_rotvec(X0[:3, :3])
    t0 = np.asarray(X0[:3, 3], dtype=np.float64).reshape(3)
    x = np.concatenate([rvec0, t0])
    x = np.asarray(x, dtype=np.float64)

    def cost_of(vec: np.ndarray) -> tuple[np.ndarray, float]:
        r = _residual_vector(vec, quest_poses, board_in_cam, translation_scale_m)
        return r, 0.5 * float(r @ r)

    r, cost = cost_of(x)
    cost_initial = cost
    lam = 1e-3
    steps_rot = 1e-6
    steps_trans = 1e-6
    iterations = 0
    converged = False
    for iterations in range(1, max_iter + 1):
        n = 6
        J = np.empty((r.size, n), dtype=np.float64)
        for j in range(n):
            h = steps_rot if j < 3 else steps_trans
            xp = x.copy()
            xm = x.copy()
            xp[j] += h
            xm[j] -= h
            rp, _ = cost_of(xp)
            rm, _ = cost_of(xm)
            J[:, j] = (rp - rm) / (2.0 * h)
        A = J.T @ J
        g = J.T @ r
        diagonal = np.maximum(np.diag(A), 1e-12)
        accepted = False
        delta = np.zeros(6, dtype=np.float64)
        for _ in range(12):
            try:
                delta = np.linalg.solve(A + lam * np.diag(diagonal), -g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            x_new = x + delta
            r_new, cost_new = cost_of(x_new)
            if math.isfinite(cost_new) and cost_new <= cost:
                improvement = cost - cost_new
                x = x_new
                r = r_new
                cost = cost_new
                lam = max(lam / 3.0, 1e-12)
                accepted = True
                break
            lam *= 10.0
        if not accepted:
            break
        if float(np.linalg.norm(delta)) < tol or improvement < 1e-16:
            converged = True
            break

    X = make_transform(rotvec_to_rot(x[:3]), x[3:6])
    info = {
        "iterations": iterations,
        "converged": converged,
        "cost_initial": cost_initial,
        "cost_final": cost,
        "translation_scale_m": translation_scale_m,
    }
    return X, info


def solve_hand_eye(
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
    methods: Sequence[str] = HAND_EYE_METHODS,
    translation_scale_m: float = 0.1,
) -> dict[str, Any]:
    """Solve AX = XB and refine; return ``X = T_quest_cam`` and diagnostics."""
    method_results = solve_hand_eye_methods(quest_poses, board_in_cam, methods)
    ok = [
        (name, data)
        for name, data in method_results.items()
        if data.get("ok")
    ]
    if not ok:
        raise RuntimeError(
            "all cv2.calibrateHandEye methods failed: "
            + "; ".join(f"{k}: {v.get('error')}" for k, v in method_results.items())
        )
    best_name, best = min(ok, key=lambda item: item[1]["cost"])
    X_refined, refine_info = refine_hand_eye(
        best["X"],
        quest_poses,
        board_in_cam,
        translation_scale_m=translation_scale_m,
    )
    return {
        "X": X_refined,
        "initial_method": best_name,
        "methods": method_results,
        "refinement": refine_info,
        "translation_scale_m": translation_scale_m,
    }


# ---------------------------------------------------------------------------
# motion coverage / observability checks
# ---------------------------------------------------------------------------


def motion_coverage(quest_poses: Sequence[np.ndarray]) -> dict[str, Any]:
    """Describe how much rotation the calibration samples contain.

    Eye-in-hand needs rotations about at least two non-parallel axes; pure
    translation leaves the rotation of X unobservable.
    """
    n = len(quest_poses)
    if n < 2:
        return {
            "max_pair_rotation_deg": 0.0,
            "median_pair_rotation_deg": 0.0,
            "axis_sv_ratio_2": 0.0,
            "axis_sv_ratio_3": 0.0,
            "single_rotation_axis": True,
        }
    pair_angles = []
    for i in range(n):
        Ri = quest_poses[i][:3, :3]
        for j in range(i + 1, n):
            pair_angles.append(rotation_error_deg(Ri, quest_poses[j][:3, :3]))
    pair_angles.sort()
    mean_Q = mean_transform(quest_poses)
    Rm = mean_Q[:3, :3]
    axes = np.array(
        [rot_to_rotvec(Rm.T @ Q[:3, :3]) for Q in quest_poses],
        dtype=np.float64,
    )
    if float(np.linalg.norm(axes)) < 1e-12:
        ratios = [0.0, 0.0]
    else:
        sv = np.linalg.svd(axes, compute_uv=False)
        s1 = float(sv[0]) if sv[0] > 1e-15 else 1.0
        ratios = [float(sv[1]) / s1, float(sv[2]) / s1]
    median_angle = pair_angles[len(pair_angles) // 2]
    return {
        "max_pair_rotation_deg": pair_angles[-1],
        "median_pair_rotation_deg": median_angle,
        "axis_sv_ratio_2": ratios[0],
        "axis_sv_ratio_3": ratios[1],
        "single_rotation_axis": ratios[0] < 0.1,
    }


def leave_one_out(
    quest_poses: Sequence[np.ndarray],
    board_in_cam: Sequence[np.ndarray],
    full_X: np.ndarray,
    methods: Sequence[str] = HAND_EYE_METHODS,
    translation_scale_m: float = 0.1,
    max_samples: int = 24,
) -> dict[str, Any]:
    """Jackknife stability: refit without each sample, compare against ``full_X``."""
    n = len(quest_poses)
    if n <= 4:
        return {"per_sample": [], "max_rotation_deg": 0.0, "max_translation_mm": 0.0}
    indices = list(range(n))
    if n > max_samples:
        # Deterministic thinning keeps the runtime bounded on large sessions.
        stride = n / max_samples
        indices = sorted({int(i * stride) for i in range(max_samples)})
    deviations = []
    for drop in indices:
        Q = [quest_poses[i] for i in range(n) if i != drop]
        C = [board_in_cam[i] for i in range(n) if i != drop]
        try:
            result = solve_hand_eye(
                Q, C, methods=methods, translation_scale_m=translation_scale_m
            )
        except Exception as exc:  # pragma: no cover - defensive
            deviations.append(
                {
                    "dropped_index": drop,
                    "ok": False,
                    "error": str(exc),
                    "rotation_deg": None,
                    "translation_mm": None,
                }
            )
            continue
        Xi = result["X"]
        rot_deg = rotation_error_deg(Xi[:3, :3], full_X[:3, :3])
        trans_mm = float(np.linalg.norm(Xi[:3, 3] - full_X[:3, 3]) * 1000.0)
        deviations.append(
            {
                "dropped_index": drop,
                "ok": True,
                "rotation_deg": rot_deg,
                "translation_mm": trans_mm,
            }
        )
    valid = [d for d in deviations if d.get("ok")]
    if not valid:
        return {"per_sample": deviations, "max_rotation_deg": 0.0, "max_translation_mm": 0.0}
    return {
        "per_sample": deviations,
        "max_rotation_deg": max(d["rotation_deg"] for d in valid),
        "max_translation_mm": max(d["translation_mm"] for d in valid),
    }
