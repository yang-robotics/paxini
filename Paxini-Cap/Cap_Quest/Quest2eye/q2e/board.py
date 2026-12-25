"""Chessboard detection, planar PnP and camera intrinsic calibration."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from .geometry import make_transform, rotation_error_deg

DEFAULT_COLS = 9
DEFAULT_ROWS = 6
DEFAULT_SQUARE_M = 0.020
DETECTORS = ("classic", "sb")


@dataclass(frozen=True)
class BoardSpec:
    """Chessboard geometry.

    ``cols`` / ``rows`` are the numbers of *inner corners* per row / column
    (OpenCV ``patternSize = (cols, rows)``).  For the classic 9x6 board that
    has 10x7 squares, ``cols = 9`` (across), ``rows = 6`` (down).
    """

    cols: int = DEFAULT_COLS
    rows: int = DEFAULT_ROWS
    square_m: float = DEFAULT_SQUARE_M
    detector: str = "classic"

    def validate(self) -> None:
        if self.cols < 3 or self.rows < 3:
            raise ValueError(
                f"棋盘格内角点行/列数至少为 3，当前 {self.cols}x{self.rows}"
            )
        if not (math.isfinite(self.square_m) and self.square_m > 0.0):
            raise ValueError(f"方格边长必须为正数（米），当前 {self.square_m}")
        if self.detector not in DETECTORS:
            raise ValueError(
                f"未知棋盘格检测器 {self.detector!r}，可选 {', '.join(DETECTORS)}"
            )

    def warnings(self) -> list[str]:
        notes: list[str] = []
        if (self.cols + self.rows) % 2 == 0:
            notes.append(
                f"棋盘格 {self.cols}x{self.rows} 内角点（{self.cols + 1}x{self.rows + 1} 格）"
                "黑白分布 180° 对称，角点顺序可能随视角翻转，"
                "建议换奇偶不同的板（如 9x6 内角点）或保持板姿态一致"
            )
        return notes

    def object_points(self) -> np.ndarray:
        """Board-plane corner coordinates in metres, row-major (N, 3)."""
        self.validate()
        points = [
            (i * self.square_m, j * self.square_m, 0.0)
            for j in range(self.rows)
            for i in range(self.cols)
        ]
        return np.asarray(points, dtype=np.float64)

    @property
    def corner_count(self) -> int:
        return self.cols * self.rows

    def to_dict(self) -> dict[str, Any]:
        return {
            "cols": self.cols,
            "rows": self.rows,
            "square_m": self.square_m,
            "detector": self.detector,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> "BoardSpec":
        data = data or {}
        spec = cls(
            cols=int(data.get("cols", DEFAULT_COLS)),
            rows=int(data.get("rows", DEFAULT_ROWS)),
            square_m=float(data.get("square_m", DEFAULT_SQUARE_M)),
            detector=str(data.get("detector", "classic")),
        )
        spec.validate()
        return spec


def detect_chessboard(gray: np.ndarray, spec: BoardSpec) -> np.ndarray | None:
    """Detect inner corners; return (N, 2) float64 pixels or ``None``.

    A single detector must be used for a whole calibration session: ``classic``
    and ``sb`` number the same physical corners in opposite order (180°
    rotation of the board frame), so mixing them silently corrupts the
    relative motions.  ``spec.detector`` is stored with every session.
    """
    import cv2

    spec.validate()
    pattern = (spec.cols, spec.rows)
    if gray.ndim != 2:
        raise ValueError("detect_chessboard expects a single-channel image")
    if spec.detector == "classic":
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCorners(gray, pattern, flags=flags)
        if not ok or corners is None:
            return None
        criteria = (
            cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,
            40,
            1e-3,
        )
        corners = cv2.cornerSubPix(
            gray, corners.astype(np.float32), (5, 5), (-1, -1), criteria
        )
        return corners.reshape(-1, 2).astype(np.float64)
    flags = (
        cv2.CALIB_CB_NORMALIZE_IMAGE
        | cv2.CALIB_CB_EXHAUSTIVE
        | cv2.CALIB_CB_ACCURACY
    )
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    if not ok or corners is None:
        return None
    return corners.reshape(-1, 2).astype(np.float64)


def _reprojection_rms(
    objp: np.ndarray,
    imgp: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> float:
    import cv2

    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, dist)
    diff = proj.reshape(-1, 2) - imgp.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))


def pnp_candidates(
    corners: np.ndarray,
    spec: BoardSpec,
    K: np.ndarray,
    dist: np.ndarray,
) -> list[dict[str, Any]]:
    """Solve planar PnP and return distinct candidates sorted by reprojection RMS.

    Each entry has ``T_cam_board`` (4x4, board frame -> camera frame),
    ``rvec``, ``tvec`` and ``reproj_rms_px``.  IPPE returns both planar pose
    solutions; near fronto-parallel views can be ambiguous, so the hand-eye
    solver is free to pick the candidate consistent with the other samples.
    """
    import cv2

    objp = spec.object_points()
    imgp = np.asarray(corners, dtype=np.float64).reshape(-1, 1, 2)
    if imgp.shape[0] != objp.shape[0]:
        raise ValueError(
            f"corners count {imgp.shape[0]} != board corner count {objp.shape[0]}"
        )
    raw: list[tuple[np.ndarray, np.ndarray]] = []
    try:
        count, rvecs, tvecs, _errs = cv2.solvePnPGeneric(
            objp, imgp, K, dist, flags=cv2.SOLVEPNP_IPPE
        )
        for i in range(int(count)):
            raw.append((np.asarray(rvecs[i]).reshape(3), np.asarray(tvecs[i]).reshape(3)))
    except Exception:
        raw = []
    if not raw:
        try:
            ok, rvec, tvec = cv2.solvePnP(
                objp, imgp, K, dist, flags=cv2.SOLVEPNP_ITERATIVE
            )
        except Exception:
            ok = False
            rvec = tvec = None
        if ok and rvec is not None and tvec is not None:
            raw.append((np.asarray(rvec).reshape(3), np.asarray(tvec).reshape(3)))

    candidates: list[dict[str, Any]] = []
    for rvec, tvec in raw:
        try:
            # LM refinement is available in OpenCV >= 4.1; fall back silently.
            rvec_ref, tvec_ref = cv2.solvePnPRefineLM(
                objp,
                imgp,
                K,
                dist,
                rvec.reshape(3, 1),
                tvec.reshape(3, 1),
            )
            rvec2 = np.asarray(rvec_ref, dtype=np.float64).reshape(3)
            tvec2 = np.asarray(tvec_ref, dtype=np.float64).reshape(3)
        except Exception:
            rvec2, tvec2 = rvec, tvec
        if not np.all(np.isfinite(rvec2)) or not np.all(np.isfinite(tvec2)):
            continue
        if tvec2[2] <= 0.0:
            # Board origin behind the camera cannot be a valid front view.
            continue
        rms = _reprojection_rms(objp, imgp, rvec2, tvec2, K, dist)
        R = cv2.Rodrigues(rvec2)[0]
        candidates.append(
            {
                "T_cam_board": make_transform(R, tvec2),
                "rvec": rvec2,
                "tvec": tvec2,
                "reproj_rms_px": rms,
            }
        )
    candidates.sort(key=lambda item: item["reproj_rms_px"])
    unique: list[dict[str, Any]] = []
    for cand in candidates:
        duplicate = False
        for kept in unique:
            rot = rotation_error_deg(
                cand["T_cam_board"][:3, :3], kept["T_cam_board"][:3, :3]
            )
            trans = float(
                np.linalg.norm(
                    cand["T_cam_board"][:3, 3] - kept["T_cam_board"][:3, 3]
                )
            )
            if rot < 0.5 and trans < 0.001:
                duplicate = True
                break
        if not duplicate:
            unique.append(cand)
    return unique


def solve_board_pose(
    corners: np.ndarray,
    spec: BoardSpec,
    K: np.ndarray,
    dist: np.ndarray,
) -> dict[str, Any] | None:
    """Return the lowest-reprojection PnP candidate, or ``None`` on failure."""
    candidates = pnp_candidates(corners, spec, K, dist)
    return candidates[0] if candidates else None


def calibrate_intrinsics(
    objpoints: Sequence[np.ndarray],
    imgpoints: Sequence[np.ndarray],
    image_size: tuple[int, int],
    reject_outliers: bool = False,
) -> dict[str, Any]:
    """Run ``cv2.calibrateCamera`` on detected views.

    Returns ``K``, ``dist`` (k1, k2, p1, p2, k3), overall RMS and per-view
    reprojection errors.  With ``reject_outliers`` the worst view is removed
    while its error exceeds ``max(1.0 px, 3 x median)`` and at least 6 views
    remain, then the calibration is rerun.
    """
    import cv2

    if len(objpoints) != len(imgpoints):
        raise ValueError("objpoints and imgpoints must have the same length")
    if len(objpoints) < 3:
        raise ValueError("内参标定至少需要 3 个有效视图（建议 10~20 个）")
    width, height = int(image_size[0]), int(image_size[1])
    # cv2.calibrateCamera requires float32 Point3f / Point2f vectors.
    objs = [np.asarray(p, dtype=np.float32).reshape(-1, 1, 3) for p in objpoints]
    imgs = [np.asarray(p, dtype=np.float32).reshape(-1, 1, 2) for p in imgpoints]
    kept = list(range(len(objs)))
    dropped: list[dict[str, Any]] = []
    per_view: list[float] = []
    rms = 0.0
    K = np.eye(3)
    dist = np.zeros(5)
    rvecs: list[Any] = []
    tvecs: list[Any] = []

    while True:
        try:
            rms_value, K, dist, rvecs, tvecs = cv2.calibrateCamera(
                objs, imgs, (width, height), None, None
            )
        except cv2.error as exc:
            raise RuntimeError(f"cv2.calibrateCamera 失败：{exc}") from exc
        rms = float(rms_value)
        dist = np.asarray(dist, dtype=np.float64).ravel()
        per_view = []
        for i in range(len(objs)):
            per_view.append(
                _reprojection_rms(
                    objs[i].reshape(-1, 3),
                    imgs[i].reshape(-1, 2),
                    rvecs[i],
                    tvecs[i],
                    K,
                    dist,
                )
            )
        if not reject_outliers or len(objs) <= 6:
            break
        errors = np.asarray(per_view)
        threshold = max(1.0, 3.0 * float(np.median(errors)))
        worst = int(np.argmax(errors))
        if float(errors[worst]) <= threshold:
            break
        dropped.append(
            {"index": kept[worst], "reproj_rms_px": float(errors[worst])}
        )
        objs.pop(worst)
        imgs.pop(worst)
        kept.pop(worst)

    return {
        "K": K,
        "dist": dist,
        "rms_px": rms,
        "per_view_rms_px": per_view,
        "kept_indices": kept,
        "dropped_views": dropped,
        "image_size": [width, height],
    }
