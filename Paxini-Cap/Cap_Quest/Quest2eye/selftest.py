#!/usr/bin/env python3
"""Offline self-test for Quest2eye (synthetic data, no hardware needed).

Run: python3.10 Quest2eye/selftest.py   (from Paxini-Cap/Cap_Quest)
or:  python3.10 Quest2eye/quest2eye.py selftest
"""

from __future__ import annotations

import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from q2e import board as board_mod  # noqa: E402
from q2e import camera as camera_mod  # noqa: E402
from q2e import geometry as geo  # noqa: E402
from q2e import io_utils  # noqa: E402
from q2e import solve as solve_mod  # noqa: E402


class Failure(AssertionError):
    pass


def check(condition: bool, message: str) -> None:
    if not condition:
        raise Failure(message)


def _rand_rot(rng: np.random.Generator) -> np.ndarray:
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    angle = rng.uniform(0.1, math.radians(100.0))
    return geo.rotvec_to_rot(axis * angle)


def _random_world_poses(rng: np.random.Generator, n: int) -> list[np.ndarray]:
    poses = []
    for _ in range(n):
        R = _rand_rot(rng)
        t = rng.uniform(-0.25, 0.25, 3)
        poses.append(geo.make_transform(R, t))
    return poses


# ---------------------------------------------------------------------------
# geometry tests
# ---------------------------------------------------------------------------


def test_geometry() -> None:
    rng = np.random.default_rng(11)
    for _ in range(20):
        R = _rand_rot(rng)
        q = geo.rot_to_quat_xyzw(R)
        check(abs(np.linalg.norm(q) - 1.0) < 1e-12, "quaternion norm")
        check(q[3] >= -1e-12, "quaternion sign canonicalisation")
        R2 = geo.quat_xyzw_to_rot(q)
        check(np.max(np.abs(R - R2)) < 1e-9, "quat roundtrip matrix")
        v = rng.normal(size=3)
        angle = rng.uniform(0.0, math.pi - 0.05)
        v = v / np.linalg.norm(v) * angle
        v2 = geo.rot_to_rotvec(geo.rotvec_to_rot(v))
        check(np.max(np.abs(v - v2)) < 1e-9, "rotvec roundtrip")
        check(
            abs(geo.rotation_angle_deg(geo.rotvec_to_rot(v)) - math.degrees(angle))
            < 1e-7,
            "rotation_angle_deg",
        )
    # 180-degree case
    R180 = geo.rotvec_to_rot(np.array([0.0, 1.0, 0.0]) * math.pi)
    q180 = geo.rot_to_quat_xyzw(R180)
    check(np.max(np.abs(geo.quat_xyzw_to_rot(q180) - R180)) < 1e-9, "180 deg quat")

    T = geo.make_transform(_rand_rot(rng), rng.normal(size=3))
    Tinv = geo.invert_transform(T)
    check(np.max(np.abs(T @ Tinv - np.eye(4))) < 1e-10, "inverse transform")
    p, q = geo.matrix_to_pose(T)
    T2 = geo.pose_to_matrix(p, q)
    check(np.max(np.abs(T - T2)) < 1e-9, "matrix<->pose roundtrip")
    pts = rng.normal(size=(5, 3))
    check(
        np.max(np.abs(geo.transform_points(T, pts) - (pts @ T[:3, :3].T + T[:3, 3])))
        < 1e-12,
        "transform_points",
    )
    check(geo.is_valid_pose7([0, 0, 0, 0, 0, 0, 1]), "valid pose")
    check(not geo.is_valid_pose7([0, 0, 0, 0, 0, 0, 0]), "zero quaternion invalid")
    check(not geo.is_valid_pose7([0, 0, float("nan"), 0, 0, 0, 1]), "nan invalid")


def test_quest_pose_convention() -> None:
    rng = np.random.default_rng(12)
    for _ in range(20):
        p = rng.normal(size=3)
        q = geo.rot_to_quat_xyzw(_rand_rot(rng))
        pose = np.concatenate([p, q])
        T = geo.quest_pose7_to_matrix(pose)
        # Raw SDK numbers are used directly: no sign flip on position/rotation.
        check(np.max(np.abs(T[:3, 3] - p)) < 1e-12, "position used unchanged")
        check(
            np.max(np.abs(T[:3, :3] - geo.quat_xyzw_to_rot(q))) < 1e-12,
            "rotation = standard quaternion matrix",
        )
        check(np.linalg.det(T[:3, :3]) > 0.999, "pose rotation is proper")
        # quaternion sign does not matter
        T_neg = geo.quest_pose7_to_matrix(np.concatenate([p, -q]))
        check(np.max(np.abs(T - T_neg)) < 1e-12, "quaternion sign invariance")


def test_hand_eye_synthetic() -> None:
    rng = np.random.default_rng(13)
    X_true = geo.make_transform(
        geo.rotvec_to_rot(np.array([0.15, -0.1, 0.2])), [0.04, -0.02, 0.09]
    )
    T_ob = geo.make_transform(
        geo.rotvec_to_rot(np.array([0.3, 0.2, -0.1])), [0.4, 0.15, 1.0]
    )
    Qs = []
    for _ in range(14):
        Q = geo.make_transform(_rand_rot(rng), rng.uniform(-0.2, 0.2, 3))
        Qs.append(Q)
    Cs = [geo.invert_transform(X_true) @ geo.invert_transform(Q) @ T_ob for Q in Qs]
    result = geo.solve_hand_eye(Qs, Cs)
    X = result["X"]
    check(
        geo.rotation_error_deg(X[:3, :3], X_true[:3, :3]) < 1e-4,
        "hand-eye rotation recovered",
    )
    check(
        np.linalg.norm(X[:3, 3] - X_true[:3, 3]) < 1e-5,
        "hand-eye translation recovered",
    )
    check(result["refinement"]["cost_final"] < 1e-12, "zero-noise residual")
    spread = geo.pose_spread(X, Qs, Cs)
    check(spread["rms_rotation_deg"] < 1e-6, "spread rotation zero")
    check(spread["rms_translation_mm"] < 1e-5, "spread translation zero")
    coverage = geo.motion_coverage(Qs)
    check(coverage["max_pair_rotation_deg"] > 15.0, "synthetic rotation coverage")
    check(not coverage["single_rotation_axis"], "synthetic axis diversity")
    loo = geo.leave_one_out(Qs, Cs, full_X=X)
    check(loo["max_rotation_deg"] < 1e-4, "leave-one-out rotation")
    check(loo["max_translation_mm"] < 1e-4, "leave-one-out translation")


# ---------------------------------------------------------------------------
# board / intrinsics / PnP tests
# ---------------------------------------------------------------------------


def _render_board(spec: board_mod.BoardSpec, grid_pts_px: np.ndarray, image_size: tuple[int, int]) -> np.ndarray:
    import cv2

    square_px = 40
    board = np.full(
        ((spec.rows + 1) * square_px, (spec.cols + 1) * square_px), 255, np.uint8
    )
    for j in range(spec.rows + 1):
        for i in range(spec.cols + 1):
            if (i + j) % 2 == 0:
                board[
                    j * square_px : (j + 1) * square_px,
                    i * square_px : (i + 1) * square_px,
                ] = 0
    src = np.float32(
        [
            [0, 0],
            [board.shape[1], 0],
            [board.shape[1], board.shape[0]],
            [0, board.shape[0]],
        ]
    )
    H = cv2.getPerspectiveTransform(src, np.float32(grid_pts_px))
    return cv2.warpPerspective(
        board, H, image_size, borderValue=255
    )


def test_board_detection() -> None:
    import cv2

    spec = board_mod.BoardSpec(9, 6, 0.02, "classic")
    check(spec.warnings() == [], "9x6 board has no parity warning")
    check(
        len(board_mod.BoardSpec(8, 6).warnings()) == 1,
        "8x6 board parity warning",
    )
    check(spec.object_points().shape == (54, 3), "object point count")
    # Render a perspective view and detect it with the classic detector.
    H_corners = np.float32([[250, 100], [1020, 150], [1000, 640], [220, 590]])
    image = _render_board(spec, H_corners, (1280, 720))
    corners = board_mod.detect_chessboard(image, spec)
    check(corners is not None, "classic chessboard detection")
    check(corners.shape == (54, 2), "detected corner count")
    # Corner order must follow the rendered board grid (invariant to 180° rotation
    # because 9x6 is asymmetric: cols+rows is odd).
    sq = 40
    board_w = (spec.cols + 1) * sq
    board_h = (spec.rows + 1) * sq
    src = np.float32([[0, 0], [board_w, 0], [board_w, board_h], [0, board_h]])
    H = cv2.getPerspectiveTransform(src, H_corners)
    grid = np.asarray(
        [[(i + 1) * sq, (j + 1) * sq] for j in range(spec.rows) for i in range(spec.cols)],
        dtype=np.float32,
    ).reshape(-1, 1, 2)
    expected = cv2.perspectiveTransform(grid, H).reshape(-1, 2)
    err = float(np.mean(np.linalg.norm(corners - expected, axis=1)))
    check(err < 2.0, f"classic corner order/positions (mean err {err:.2f}px)")
    rotated = cv2.rotate(image, cv2.ROTATE_180)
    corners_rot = board_mod.detect_chessboard(rotated, spec)
    check(corners_rot is not None, "detection on 180-rotated image")
    mapped = corners_rot.copy()
    mapped[:, 0] = 1279.0 - mapped[:, 0]
    mapped[:, 1] = 719.0 - mapped[:, 1]
    err_rot = float(np.mean(np.linalg.norm(corners - mapped, axis=1)))
    check(
        err_rot < 2.0,
        f"classic corner order invariant to 180° image rotation (err {err_rot:.2f}px)",
    )


def _project_views(
    rng: np.random.Generator,
    spec: board_mod.BoardSpec,
    K: np.ndarray,
    dist: np.ndarray,
    n_views: int,
    image_size: tuple[int, int],
    noise_px: float,
) -> tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray]]:
    """Return (objpoints, noisy image points, true T_cam_board) for valid views."""
    import cv2

    objp = spec.object_points()
    width, height = image_size
    objs: list[np.ndarray] = []
    imgs: list[np.ndarray] = []
    poses: list[np.ndarray] = []
    attempts = 0
    while len(objs) < n_views and attempts < 500:
        attempts += 1
        # Camera sits in front of the board (board is at z=0, camera forward is
        # board frame -Z after the base rotation diag(1,-1,-1)).
        base_R = np.diag([1.0, -1.0, -1.0])
        # Perturb orientation in camera-local frame so that views cover tilts.
        tilt_axis = rng.normal(size=3)
        tilt_axis /= np.linalg.norm(tilt_axis)
        tilt = geo.rotvec_to_rot(tilt_axis * math.radians(rng.uniform(2.0, 28.0)))
        roll = geo.rotvec_to_rot(
            np.array([0.0, 0.0, 1.0]) * math.radians(rng.uniform(-35.0, 35.0))
        )
        R_wc = base_R @ tilt @ roll
        t_wc = np.array(
            [
                rng.uniform(-0.07, 0.07),
                rng.uniform(-0.05, 0.05),
                rng.uniform(0.45, 0.65),
            ]
        )
        # Board frame is world; camera pose in world is T_wc (camera -> world).
        T_wc = geo.make_transform(R_wc, t_wc)
        T_cw = geo.invert_transform(T_wc)  # board(world) -> camera
        rvec = geo.rot_to_rotvec(T_cw[:3, :3]).reshape(3, 1)
        tvec = T_cw[:3, 3].reshape(3, 1)
        proj, _ = cv2.projectPoints(objp, rvec, tvec, K, dist)
        pts = proj.reshape(-1, 2)
        if not np.all(np.isfinite(pts)):
            continue
        margin = 8.0
        if (
            pts[:, 0].min() < margin
            or pts[:, 0].max() > width - margin
            or pts[:, 1].min() < margin
            or pts[:, 1].max() > height - margin
        ):
            continue
        # Check the board is fully in front of the camera.
        cam_pts = geo.transform_points(T_cw, objp)
        if cam_pts[:, 2].min() < 0.05:
            continue
        noisy = pts + rng.normal(0.0, noise_px, pts.shape)
        objs.append(objp.astype(np.float64))
        imgs.append(noisy.astype(np.float64))
        poses.append(T_cw)
    if len(objs) < n_views:
        raise Failure(f"could only generate {len(objs)} valid synthetic views")
    return objs, imgs, poses


def test_pnp_and_intrinsics() -> None:
    rng = np.random.default_rng(14)
    spec = board_mod.BoardSpec(9, 6, 0.02, "classic")
    K_true = np.array(
        [[820.0, 0.0, 640.0], [0.0, 815.0, 360.0], [0.0, 0.0, 1.0]]
    )
    dist_true = np.array([0.02, -0.03, 0.0005, -0.0005, 0.0])
    image_size = (1280, 720)
    objs, imgs, poses = _project_views(
        rng, spec, K_true, dist_true, 16, image_size, noise_px=0.15
    )
    # PnP on each noisy view.
    max_rot = 0.0
    max_trans = 0.0
    for imgp, true_pose in zip(imgs, poses):
        candidates = board_mod.pnp_candidates(imgp, spec, K_true, dist_true)
        check(len(candidates) >= 1, "PnP returns candidates")
        best = min(
            candidates,
            key=lambda c: geo.rotation_error_deg(
                c["T_cam_board"][:3, :3], true_pose[:3, :3]
            )
            + 100.0 * np.linalg.norm(c["T_cam_board"][:3, 3] - true_pose[:3, 3]),
        )
        max_rot = max(
            max_rot, geo.rotation_error_deg(best["T_cam_board"][:3, :3], true_pose[:3, :3])
        )
        max_trans = max(
            max_trans,
            float(np.linalg.norm(best["T_cam_board"][:3, 3] - true_pose[:3, 3]) * 1000.0),
        )
        check(best["reproj_rms_px"] < 0.8, "PnP reprojection RMS")
    check(max_rot < 1.5, f"PnP rotation error {max_rot:.3f}°")
    check(max_trans < 2.0, f"PnP translation error {max_trans:.3f} mm")

    # Intrinsic calibration from the same synthetic views.
    result = board_mod.calibrate_intrinsics(objs, imgs, image_size)
    K = result["K"]
    fx_err = abs(K[0, 0] - K_true[0, 0]) / K_true[0, 0]
    fy_err = abs(K[1, 1] - K_true[1, 1]) / K_true[1, 1]
    check(fx_err < 0.02 and fy_err < 0.02, f"intrinsics focal error {fx_err:.4f}/{fy_err:.4f}")
    check(abs(K[0, 2] - K_true[0, 2]) < 8.0, "intrinsics cx")
    check(abs(K[1, 2] - K_true[1, 2]) < 8.0, "intrinsics cy")
    check(result["rms_px"] < 0.5, f"intrinsics rms {result['rms_px']:.3f}px")


# ---------------------------------------------------------------------------
# end-to-end synthetic hand-eye session (raw SDK pose + PnP + solve)
# ---------------------------------------------------------------------------


def _build_synthetic_session(
    tmp: Path,
    rng: np.random.Generator,
    *,
    n_samples: int = 14,
    noise_px: float = 0.15,
    corrupt_index: int | None = None,
) -> tuple[Path, np.ndarray]:
    spec = board_mod.BoardSpec(9, 6, 0.02, "classic")
    K = np.array([[820.0, 0.0, 640.0], [0.0, 815.0, 360.0], [0.0, 0.0, 1.0]])
    dist = np.array([0.02, -0.03, 0.0005, -0.0005, 0.0])
    image_size = (1280, 720)
    objs, imgs, Cs = _project_views(
        rng, spec, K, dist, n_samples, image_size, noise_px
    )
    # Physical gripper -> camera transform (camera mounted on the tracked body).
    X_phys = geo.make_transform(
        geo.rotvec_to_rot(np.array([0.12, -0.08, 0.1])), [0.035, -0.015, 0.07]
    )
    samples = []
    for index, (imgp, C) in enumerate(zip(imgs, Cs)):
        # Board is the world frame: C = T_cam_board = inv(T_world_camera).
        T_wc = geo.invert_transform(C)
        # T_world_gripper = T_world_camera @ inv(T_gripper_camera)
        T_wg = T_wc @ geo.invert_transform(X_phys)
        # Real-device convention: raw SDK pose numbers are used directly as
        # the right-handed pose T_world_gripper (no axis flip).
        p_sdk, q_sdk = geo.matrix_to_pose(T_wg)
        raw_pose = np.concatenate([p_sdk, q_sdk])
        if corrupt_index == index:
            raw_pose[:3] += np.array([0.06, -0.04, 0.05])
        samples.append(
            {
                "index": index,
                "image": f"images/{index:04d}.png",
                "captured_at": "2026-01-01T00:00:00+00:00",
                "camera_size": list(image_size),
                "quest": {
                    "source": "controller.right",
                    "raw_pose_xyzw": raw_pose.tolist(),
                    "T_origin_quest": geo.quest_pose7_to_matrix(raw_pose).tolist(),
                    "host_monotonic_ns": 0,
                    "host_unix_ns": 0,
                    "sdk_timestamp_ns": 0,
                    "sequence": index,
                    "skew_ms": 0.5,
                    "tracked": True,
                },
                "board": {
                    "corners_px": imgp.tolist(),
                    "reproj_rms_px": 0.2,
                },
            }
        )
    tmp.mkdir(parents=True, exist_ok=True)
    session = {
        "tool": "quest2eye",
        "version": "test",
        "kind": "hand_eye_capture_session",
        "created_at": "2026-01-01T00:00:00+00:00",
        "updated_at": "2026-01-01T00:00:00+00:00",
        "status": "completed",
        "board": spec.to_dict(),
        "intrinsics": {
            "K": K.tolist(),
            "dist": dist.tolist(),
            "width": image_size[0],
            "height": image_size[1],
            "rms_px": 0.15,
            "source_path": None,
            "sha256": None,
        },
        "pose_source": {
            "requested": "controller",
            "side_requested": "right",
            "resolved": "controller.right",
            "canonical": "controller.right",
            "rate_hz": 120.0,
        },
        "camera": {"profile": {"is_pxcap": True}, "capture": {}},
        "width": image_size[0],
        "height": image_size[1],
        "samples": len(samples),
    }
    io_utils.write_json_atomic(tmp / "session.json", session)
    io_utils.write_json_atomic(
        tmp / "samples.json",
        {"tool": "quest2eye", "version": "test", "kind": "hand_eye_samples", "samples": samples},
    )
    return tmp, geo.invert_transform(X_phys)  # expected headline T_quest_to_cam


def test_end_to_end_solve() -> None:
    rng = np.random.default_rng(15)
    with tempfile.TemporaryDirectory(prefix="quest2eye_selftest_") as tmp_name:
        tmp, expected_T = _build_synthetic_session(Path(tmp_name) / "sess", rng)
        out_path = tmp / "result.json"
        result = solve_mod.solve_session(tmp, out_path=out_path, jackknife=True)
        check(out_path.is_file(), "result.json written")
        T = np.asarray(result["T_quest_to_cam"], dtype=np.float64)
        rot_err = geo.rotation_error_deg(T[:3, :3], expected_T[:3, :3])
        trans_err = float(np.linalg.norm(T[:3, 3] - expected_T[:3, 3]) * 1000.0)
        check(rot_err < 0.5, f"end-to-end rotation error {rot_err:.3f}°")
        check(trans_err < 1.5, f"end-to-end translation error {trans_err:.3f} mm")
        # Primary matrix direction / inverse consistency.
        X = np.asarray(result["T_cam_to_quest"], dtype=np.float64)
        check(np.max(np.abs(T @ X - np.eye(4))) < 1e-9, "T_quest_to_cam inverse")
        check(np.linalg.det(T[:3, :3]) > 0.999, "T_quest_to_cam proper rotation")
        # Raw SDK pose numbers are the frame used directly: the compatibility
        # aliases equal the primary matrices.
        T_sdk = np.asarray(result["T_quest_sdk_to_cam"], dtype=np.float64)
        check(np.max(np.abs(T_sdk - T)) < 1e-12, "T_quest_sdk_to_cam alias")
        T_cam2sdk = np.asarray(result["T_cam_to_quest_sdk"], dtype=np.float64)
        check(
            np.max(np.abs(T_cam2sdk - X)) < 1e-12,
            "T_cam_to_quest_sdk alias",
        )
        quality = result["quality"]
        check(quality["rms_rotation_deg"] < 0.5, "end-to-end residual rotation")
        check(quality["rms_translation_mm"] < 1.5, "end-to-end residual translation")
        check(quality["rms_within_5mm_1deg"], "G4 criterion flag")
        check(result["samples_used"] == 14, "all synthetic samples used")
        check(
            quality["leave_one_out"] is not None
            and quality["leave_one_out"]["max_rotation_deg"] < 1.0,
            "leave-one-out stable",
        )
        # JSON round-trip sanity
        loaded = json.loads(out_path.read_text(encoding="utf-8"))
        check(loaded["kind"] == "quest_to_camera_hand_eye", "result kind")
        check("T_quest_to_cam" in loaded and "T_quest_sdk_to_cam" in loaded, "result keys")

        # Outlier rejection drops a corrupted sample and recovers the transform.
        tmp2, expected_T2 = _build_synthetic_session(
            Path(tmp_name) / "sess_bad", np.random.default_rng(16), corrupt_index=3
        )
        result2 = solve_mod.solve_session(
            tmp2,
            reject_outliers=True,
            jackknife=False,
            max_residual_deg=2.0,
            max_residual_mm=10.0,
        )
        dropped = [d["sample_index"] for d in result2["dropped_outliers"]]
        check(dropped == [3], f"outlier sample dropped: {dropped}")
        T2 = np.asarray(result2["T_quest_to_cam"], dtype=np.float64)
        check(
            geo.rotation_error_deg(T2[:3, :3], expected_T2[:3, :3]) < 1.0,
            "transform recovered after outlier rejection",
        )


def test_verify_scene() -> None:
    from q2e import verify as verify_mod

    rng = np.random.default_rng(17)
    with tempfile.TemporaryDirectory(prefix="quest2eye_verify_") as tmp_name:
        sess_dir, _expected = _build_synthetic_session(
            Path(tmp_name) / "sess", rng, n_samples=10
        )
        res_path = sess_dir / "result.json"
        solve_mod.solve_session(sess_dir, out_path=res_path, jackknife=False)
        data = verify_mod.build_verification(sess_dir, res_path)
        check(len(data["samples"]) == 10, "verify plotted sample count")
        check(data["matched_result_session"], "verify matched result session")
        check(data["rms_rotation_deg"] < 0.5, "verify board spread rotation")
        check(data["rms_translation_mm"] < 1.5, "verify board spread translation")
        check(data["corner_max_mm"] < 3.0, "verify corner overlap")
        # In the synthetic session the board frame is the world frame.
        mean_W = data["reference_board_pose"]
        check(
            geo.rotation_error_deg(mean_W[:3, :3], np.eye(3)) < 1.0,
            "verify board orientation",
        )
        check(
            np.linalg.norm(mean_W[:3, 3]) * 1000.0 < 5.0,
            "verify board translation",
        )
        png = sess_dir / "verify.png"
        saved = verify_mod.plot_verification(data, save_path=png, show=False)
        check(
            saved is not None and png.is_file() and png.stat().st_size > 1000,
            "verify PNG written",
        )
        from q2e import verify_html as verify_html_mod

        html = sess_dir / "verify.html"
        saved_html = verify_html_mod.write_verify_html(data, html)
        check(
            saved_html.is_file() and html.stat().st_size > 5000,
            "verify HTML written",
        )
        html_text = html.read_text(encoding="utf-8")
        check(
            "const DATA =" in html_text
            and "T_quest_to_cam" in html_text
            and "__PAYLOAD__" not in html_text,
            "verify HTML content",
        )
        # Independent verification: a fresh session checked against the old result.
        new_dir, _ = _build_synthetic_session(
            Path(tmp_name) / "new_sess", np.random.default_rng(18), n_samples=8
        )
        data2 = verify_mod.build_verification(new_dir, res_path)
        check(not data2["matched_result_session"], "independent verify session")
        check(len(data2["samples"]) == 8, "independent verify sample count")
        check(
            data2["rms_rotation_deg"] < 0.5
            and data2["rms_translation_mm"] < 1.5,
            "independent verify board spread",
        )


# ---------------------------------------------------------------------------
# misc helpers
# ---------------------------------------------------------------------------


def test_camera_selection() -> None:
    def dev(node: str, vid: str, pid: str, index: int = 0, name: str = "MASTER Camera"):
        return camera_mod.CameraDevice(
            path=f"/dev/{node}",
            name=name,
            vendor_id=vid,
            product_id=pid,
            index=index,
            usb_path=f"/sys/{node}",
        )

    left_thumb = dev("video2", "0c45", "c000")
    left_other = dev("video6", "0c45", "cc00")
    right_thumb = dev("video4", "0c45", "000c")
    right_other = dev("video8", "0c45", "00cc")
    laptop = dev("video0", "bison", "1234", name="BisonCam")
    all_devices = [laptop, left_thumb, left_other, right_thumb, right_other]
    left_glove_devices = [laptop, left_thumb, left_other]
    check(left_thumb.glove_side == "left" and left_thumb.wrist_side == "thumb", "PID table")
    check(laptop.glove_side is None and not laptop.is_pxcap, "non-PXCap device")
    check(
        camera_mod.resolve_camera("thumb", left_glove_devices) is left_thumb,
        "thumb selector",
    )
    check(
        camera_mod.resolve_camera("left", left_glove_devices) is left_thumb,
        "left alias",
    )
    check(
        camera_mod.resolve_camera("other", left_glove_devices) is left_other,
        "other selector",
    )
    check(
        camera_mod.resolve_camera("right", left_glove_devices) is left_other,
        "right alias",
    )
    check(
        camera_mod.resolve_camera("right_thumb", all_devices) is right_thumb,
        "exact selector",
    )
    check(
        camera_mod.resolve_camera("left_other", all_devices) is left_other,
        "exact selector left_other",
    )
    check(
        camera_mod.resolve_camera("/dev/video8", all_devices) is right_other,
        "path selector",
    )
    check(
        camera_mod.resolve_camera("auto", [laptop, left_thumb]) is left_thumb,
        "auto single PXCap",
    )
    for selector, devices in (
        ("auto", [laptop, left_thumb, left_other]),
        ("auto", [laptop]),
        ("thumb", all_devices),
    ):
        try:
            camera_mod.resolve_camera(selector, devices)
        except RuntimeError:
            pass
        else:
            raise Failure(f"expected resolve_camera({selector!r}) to fail")
    # Also check intrinsics JSON normalisation / snapshot round-trip.
    doc = {
        "K": [[800, 0, 640], [0, 800, 360], [0, 0, 1]],
        "dist": [0.01, -0.02, 0.0, 0.0, 0.0],
        "width": 1280,
        "height": 720,
        "rms_px": 0.2,
    }
    norm = io_utils.normalize_intrinsics(doc)
    snap = io_utils.intrinsics_to_dict(norm)
    check(snap["width"] == 1280 and len(snap["dist"]) == 5, "intrinsics snapshot")


def test_quest_pose_source_parsing() -> None:
    from q2e import quest_source

    check(quest_source.normalize_pose_source("head")[2] == "head", "head source")
    check(
        quest_source.normalize_pose_source("controller", "left")[2] == "controller.left",
        "controller left",
    )
    check(
        quest_source.normalize_pose_source("hand_right")[2] == "hand.right",
        "hand_right compact",
    )
    check(
        not quest_source.is_tracked_pose7([0, 0, 0, 0, 0, 0, 1]),
        "zero placeholder pose is untracked",
    )
    check(
        quest_source.is_tracked_pose7([0.1, -0.2, 0.3, 0, 0, 0, 1]),
        "real pose with identity orientation is tracked",
    )
    try:
        quest_source.normalize_pose_source("controller", None)
    except quest_source.QuestSourceError:
        pass
    else:
        raise Failure("controller without side should fail")


TESTS = [
    ("geometry: quaternion / transforms", test_geometry),
    ("geometry: Quest SDK pose convention (raw, no flip)", test_quest_pose_convention),
    ("geometry: synthetic AX = XB solve + refinement", test_hand_eye_synthetic),
    ("board: chessboard detection / corner ordering", test_board_detection),
    ("board: synthetic PnP + intrinsics calibration", test_pnp_and_intrinsics),
    ("pipeline: end-to-end synthetic session + outlier rejection", test_end_to_end_solve),
    ("verify: 3D reconstruction + independent session + PNG", test_verify_scene),
    ("camera: PXCap selector resolution", test_camera_selection),
    ("quest: pose source parsing", test_quest_pose_source_parsing),
]


def run_selftest(verbose: bool = False) -> int:
    passed = 0
    failed = []
    for name, func in TESTS:
        try:
            func()
        except Exception as exc:  # noqa: BLE001 - report every failure
            failed.append((name, exc))
            print(f"[FAIL] {name}: {type(exc).__name__}: {exc}", flush=True)
        else:
            passed += 1
            print(f"[OK]   {name}", flush=True)
    print(f"\nQuest2eye selftest: {passed}/{len(TESTS)} 通过，{len(failed)} 失败")
    if failed:
        for name, exc in failed:
            print(f"  - {name}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(run_selftest(verbose=True))
