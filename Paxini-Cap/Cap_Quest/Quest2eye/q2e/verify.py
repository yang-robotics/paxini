"""Visual check of a calibrated Quest2eye transform in one 3D view.

For every (valid) sample in a capture session the session stores a raw Quest
pose ``Q_i`` and the checkerboard corners seen by the camera.  Using the
calibration result ``X = T_cam_to_quest`` (camera -> Quest tracked-pose frame)
we reconstruct, in the right-handed Quest tracking-origin frame:

* the Quest tracked-pose frame: ``Q_i``                         (dashed axes)
* the camera frame:             ``T_origin_cam = Q_i @ X``      (solid axes)
* the checkerboard:            ``T_origin_board = Q_i @ X @ C_i``

If the matrix is roughly correct:
* all samples' reconstructed checkerboards coincide at the same fixed spot,
  and the per-sample rotation/translation residuals are small;
* ``camera +Z`` (blue axis) and the camera-to-board rays point at the
  checkerboard, from the camera origin at the right side of the Quest pose
  frame.

The figure is drawn with matplotlib (interactive window when a display is
available, otherwise saved to PNG).
"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any

import numpy as np

from . import board as board_mod
from . import geometry as geo
from .io_utils import normalize_intrinsics, read_json

AXIS_COLORS = {"x": "#d62728", "y": "#2ca02c", "z": "#1f77b4"}


def _log(message: str) -> None:
    print(message, flush=True)


def _warn(message: str) -> None:
    import sys

    print(f"[警告] {message}", file=sys.stderr, flush=True)


# ---------------------------------------------------------------------------
# board wireframe in board coordinates
# ---------------------------------------------------------------------------


def board_wireframe_board_frame(spec: board_mod.BoardSpec) -> list[np.ndarray]:
    """Polylines (board frame, z=0) for the outer border and inner grid lines."""
    s = spec.square_m
    x0, x1 = -0.5 * s, (spec.cols - 0.5) * s
    y0, y1 = -0.5 * s, (spec.rows - 0.5) * s
    lines: list[np.ndarray] = []
    # Outer rectangle
    lines.append(
        np.array(
            [[x0, y0, 0.0], [x1, y0, 0.0], [x1, y1, 0.0], [x0, y1, 0.0], [x0, y0, 0.0]],
            dtype=np.float64,
        )
    )
    for j in range(spec.rows):
        y = j * s
        lines.append(np.array([[x0, y, 0.0], [x1, y, 0.0]], dtype=np.float64))
    for i in range(spec.cols):
        x = i * s
        lines.append(np.array([[x, y0, 0.0], [x, y1, 0.0]], dtype=np.float64))
    return lines


def board_outer_corners_board_frame(spec: board_mod.BoardSpec) -> np.ndarray:
    """Four outer board corners (4, 3) in board coordinates."""
    s = spec.square_m
    return np.array(
        [
            [-0.5 * s, -0.5 * s, 0.0],
            [(spec.cols - 0.5) * s, -0.5 * s, 0.0],
            [(spec.cols - 0.5) * s, (spec.rows - 0.5) * s, 0.0],
            [-0.5 * s, (spec.rows - 0.5) * s, 0.0],
        ],
        dtype=np.float64,
    )


# ---------------------------------------------------------------------------
# data assembly (no matplotlib dependency)
# ---------------------------------------------------------------------------


def build_verification(
    session_dir: str | Path,
    result_path: str | Path | None = None,
    *,
    max_reproj_px: float = 2.0,
) -> dict[str, Any]:
    """Reconstruct camera frames and board poses in Quest tracking-origin."""
    session_root = Path(session_dir)
    if result_path is None:
        result_path = session_root / "result.json"
    result_file = Path(result_path)
    session_file = session_root / "session.json"
    samples_file = session_root / "samples.json"
    for path in (session_file, samples_file, result_file):
        if not path.is_file():
            raise RuntimeError(f"找不到文件：{path}")
    session = read_json(session_file)
    samples_doc = read_json(samples_file)
    result = read_json(result_file)
    samples = (
        samples_doc.get("samples")
        if isinstance(samples_doc, dict)
        else samples_doc
    )
    if not isinstance(samples, list) or not samples:
        raise RuntimeError("samples.json 中没有样本")

    spec = board_mod.BoardSpec.from_dict(session.get("board"))
    board_warnings = spec.warnings()

    if not isinstance(result, dict) or "T_quest_to_cam" not in result:
        raise RuntimeError("结果 JSON 缺少 T_quest_to_cam；请先运行 solve")
    T_q2c = np.asarray(result["T_quest_to_cam"], dtype=np.float64)
    if T_q2c.shape != (4, 4) or not np.all(np.isfinite(T_q2c)):
        raise RuntimeError("结果 JSON 的 T_quest_to_cam 不是有效的 4x4 矩阵")
    if isinstance(result.get("T_cam_to_quest"), list):
        X = np.asarray(result["T_cam_to_quest"], dtype=np.float64)
        if X.shape != (4, 4) or not np.all(np.isfinite(X)):
            X = geo.invert_transform(T_q2c)
    else:
        X = geo.invert_transform(T_q2c)

    # Intrinsics: the session snapshot belongs to the images being plotted;
    # fall back to the result snapshot for old/hand-made sessions.
    intr = None
    if isinstance(session.get("intrinsics"), dict):
        try:
            intr = normalize_intrinsics(session["intrinsics"], "session.json")
        except ValueError:
            intr = None
    if intr is None and isinstance(result.get("intrinsics"), dict):
        intr = normalize_intrinsics(result["intrinsics"], str(result_file))
    if intr is None:
        raise RuntimeError("找不到内参：session.json 与结果 JSON 都没有 K/dist")
    K, dist = intr["K"], intr["dist"]

    # Reference board pose from the result, used to pick the right PnP
    # candidate when IPPE is ambiguous.
    ref_board: np.ndarray | None = None
    ref_raw = (result.get("quality") or {}).get("reference_board_pose_in_quest_rh")
    if isinstance(ref_raw, list):
        try:
            arr = np.asarray(ref_raw, dtype=np.float64)
            if arr.shape == (4, 4) and np.all(np.isfinite(arr)):
                ref_board = arr
        except (TypeError, ValueError):
            ref_board = None

    same_session = False
    try:
        if result.get("session_dir"):
            same_session = (
                Path(str(result["session_dir"])).resolve() == session_root.resolve()
            )
    except OSError:
        same_session = False

    samples_by_index: dict[Any, dict[str, Any]] = {}
    ordered_keys: list[Any] = []
    for pos, sample in enumerate(samples):
        if not isinstance(sample, dict):
            continue
        key = sample.get("index", pos)
        if key not in samples_by_index:
            samples_by_index[key] = sample
            ordered_keys.append(key)
    selected_keys = list(ordered_keys)
    if same_session and isinstance(result.get("used_sample_indices"), list):
        allowed = {
            key
            for key in result["used_sample_indices"]
            if key in samples_by_index
        }
        if allowed:
            selected_keys = [key for key in ordered_keys if key in allowed]

    wireframe_board = board_wireframe_board_frame(spec)
    outer_corners_board = board_outer_corners_board_frame(spec)
    objp = spec.object_points()

    entries: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    for key in selected_keys:
        sample = samples_by_index[key]
        quest = sample.get("quest") or {}
        raw_pose = quest.get("raw_pose_xyzw")
        if not geo.is_valid_pose7(raw_pose):
            skipped.append({"sample_index": key, "reason": "Quest 位姿无效"})
            continue
        board_info = sample.get("board") or {}
        try:
            corners = np.asarray(
                board_info.get("corners_px"), dtype=np.float64
            ).reshape(-1, 2)
        except (TypeError, ValueError):
            corners = np.zeros((0, 2))
        if corners.shape[0] != spec.corner_count:
            skipped.append({"sample_index": key, "reason": "棋盘格角点缺失"})
            continue
        candidates = board_mod.pnp_candidates(corners, spec, K, dist)
        candidates = [
            cand for cand in candidates if cand["reproj_rms_px"] <= max_reproj_px
        ]
        if not candidates:
            skipped.append({"sample_index": key, "reason": "PnP 失败或重投影过大"})
            continue
        Q = geo.quest_pose7_to_matrix(raw_pose)
        if ref_board is not None:
            def score(cand: dict[str, Any]) -> float:
                W = Q @ X @ cand["T_cam_board"]
                rot = geo.rotation_error_deg(ref_board[:3, :3], W[:3, :3])
                trans = float(np.linalg.norm(W[:3, 3] - ref_board[:3, 3]) * 1000.0)
                return (rot / 1.0) ** 2 + (trans / 5.0) ** 2

            chosen = min(candidates, key=score)
        else:
            chosen = candidates[0]
        C = chosen["T_cam_board"]
        T_origin_cam = Q @ X
        W = Q @ X @ C
        entries.append(
            {
                "sample_index": key,
                "Q": Q,
                "C": C,
                "T_origin_cam": T_origin_cam,
                "T_origin_board": W,
                "pose_origin": Q[:3, 3].copy(),
                "cam_origin": T_origin_cam[:3, 3].copy(),
                "board_origin": W[:3, 3].copy(),
                "reproj_rms_px": float(chosen["reproj_rms_px"]),
                "board_wireframe_world": [
                    geo.transform_points(W, line) for line in wireframe_board
                ],
                "outer_corners_world": geo.transform_points(W, outer_corners_board),
                "grid_corners_world": geo.transform_points(W, objp),
                "cand_count": len(candidates),
            }
        )
    if not entries:
        raise RuntimeError(
            "没有可用于验证的样本"
            + (
                "：" + "; ".join(f"#{s['sample_index']}: {s['reason']}" for s in skipped)
                if skipped
                else ""
            )
        )

    # Consistency of the reconstructed fixed board across samples.
    Ws = [entry["T_origin_board"] for entry in entries]
    mean_W = geo.mean_transform(Ws)
    deviations = []
    rot_sq = 0.0
    trans_sq = 0.0
    for entry in entries:
        W = entry["T_origin_board"]
        rot_deg = geo.rotation_error_deg(mean_W[:3, :3], W[:3, :3])
        trans_mm = float(np.linalg.norm(W[:3, 3] - mean_W[:3, 3]) * 1000.0)
        rot_sq += rot_deg * rot_deg
        trans_sq += trans_mm * trans_mm
        deviations.append(
            {
                "sample_index": entry["sample_index"],
                "rotation_deg": rot_deg,
                "translation_mm": trans_mm,
            }
        )
    n = len(entries)
    # Spread of the actual board corner points in tracking-origin (metric for
    # the visual overlap of the translucent board outlines).
    all_corner_sets = np.stack([entry["grid_corners_world"] for entry in entries])
    mean_corners = all_corner_sets.mean(axis=0)
    diff = all_corner_sets - mean_corners[None, :, :]
    corner_dist_mm = np.linalg.norm(diff, axis=2) * 1000.0
    corner_rms_mm = float(np.sqrt(np.mean(corner_dist_mm ** 2)))
    corner_max_mm = float(np.max(corner_dist_mm))

    return {
        "session_dir": str(session_root.resolve()),
        "result_path": str(result_file.resolve()),
        "matched_result_session": same_session,
        "board": spec.to_dict(),
        "board_warnings": board_warnings,
        "intrinsics": {
            "width": intr["width"],
            "height": intr["height"],
            "rms_px": intr.get("rms_px"),
        },
        "T_quest_to_cam": T_q2c,
        "T_cam_to_quest": X,
        "intr": intr,
        "samples": entries,
        "skipped": skipped,
        "reference_board_pose": mean_W,
        "reference_wireframe_world": [
            geo.transform_points(mean_W, line) for line in wireframe_board
        ],
        "deviations": deviations,
        "rms_rotation_deg": math.sqrt(rot_sq / n),
        "rms_translation_mm": math.sqrt(trans_sq / n),
        "max_rotation_deg": max(d["rotation_deg"] for d in deviations),
        "max_translation_mm": max(d["translation_mm"] for d in deviations),
        "corner_rms_mm": corner_rms_mm,
        "corner_max_mm": corner_max_mm,
        "mount_translation_mm": float(np.linalg.norm(X[:3, 3]) * 1000.0),
    }


# ---------------------------------------------------------------------------
# matplotlib rendering
# ---------------------------------------------------------------------------


def _draw_frame(
    ax: Any,
    T: np.ndarray,
    length: float,
    *,
    lw: float = 2.5,
    linestyle: str = "-",
    alpha: float = 1.0,
) -> None:
    origin = T[:3, 3]
    R = T[:3, :3]
    for k, axis in enumerate(("x", "y", "z")):
        end = origin + R[:, k] * length
        ax.plot(
            [origin[0], end[0]],
            [origin[1], end[1]],
            [origin[2], end[2]],
            color=AXIS_COLORS[axis],
            lw=lw,
            linestyle=linestyle,
            alpha=alpha,
            solid_capstyle="round",
        )
        ax.scatter(
            [end[0]],
            [end[1]],
            [end[2]],
            color=AXIS_COLORS[axis],
            s=14,
            alpha=alpha,
        )


def plot_verification(
    data: dict[str, Any],
    *,
    save_path: str | Path | None = None,
    show: bool = True,
    frame_sample: int | None = None,
    all_frames: bool = False,
) -> Path | None:
    """Draw one 3D view of Quest pose frames, camera frames and checkerboards."""
    import matplotlib

    if not show:
        try:
            matplotlib.use("Agg", force=True)
        except Exception:
            pass
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    entries = data["samples"]
    available = [entry["sample_index"] for entry in entries]
    if all_frames:
        frame_keys = available
    else:
        if frame_sample is None:
            frame_keys = [available[0]]
        elif frame_sample in available:
            frame_keys = [frame_sample]
        else:
            raise RuntimeError(
                f"--frame-sample {frame_sample} 不在参与可视化的样本里：{available}"
            )

    origins = np.vstack(
        [
            np.zeros((1, 3)),
            np.vstack([e["pose_origin"] for e in entries]),
            np.vstack([e["cam_origin"] for e in entries]),
            np.vstack([e["outer_corners_world"] for e in entries]),
        ]
    )
    mins = origins.min(axis=0)
    maxs = origins.max(axis=0)
    span = float(np.max(maxs - mins))
    span = max(span, 0.2)
    axis_len = 0.16 * span
    pad = max(0.10 * span, 0.04)

    fig = plt.figure(figsize=(11.5, 8.5))
    ax = fig.add_subplot(111, projection="3d")

    # Tracking-origin frame at (0, 0, 0).
    _draw_frame(ax, np.eye(4), axis_len, lw=3.0, linestyle="-", alpha=1.0)

    # All reconstructed checkerboards (translucent) + mean outline.
    colors = plt.cm.tab20(np.linspace(0, 1, max(len(entries), 1)))
    for idx, entry in enumerate(entries):
        color = colors[idx % len(colors)]
        for line in entry["board_wireframe_world"]:
            ax.plot(
                line[:, 0],
                line[:, 1],
                line[:, 2],
                color=color,
                lw=0.9,
                alpha=0.45,
            )
    for line in data["reference_wireframe_world"]:
        ax.plot(
            line[:, 0],
            line[:, 1],
            line[:, 2],
            color="#111111",
            lw=2.0,
            alpha=0.95,
        )

    entry_by_key = {entry["sample_index"]: entry for entry in entries}
    for key in frame_keys:
        entry = entry_by_key[key]
        # Quest tracked-pose frame (dashed) and camera frame (solid).
        _draw_frame(ax, entry["Q"], axis_len * 0.85, lw=2.2, linestyle="--", alpha=0.95)
        _draw_frame(ax, entry["T_origin_cam"], axis_len, lw=2.9, linestyle="-", alpha=1.0)
        # Camera-to-board rays (frustum to the four outer board corners).
        cam = entry["cam_origin"]
        for corner in entry["outer_corners_world"]:
            ax.plot(
                [cam[0], corner[0]],
                [cam[1], corner[1]],
                [cam[2], corner[2]],
                color="#ff7f0e",
                lw=1.0,
                linestyle=":",
                alpha=0.8,
            )
        ax.scatter([cam[0]], [cam[1]], [cam[2]], color="#ff7f0e", s=22, alpha=0.9)
        ax.text(*entry["pose_origin"], f" Q#{key}", fontsize=8, color="#222222")
        ax.text(*entry["cam_origin"], f" C#{key}", fontsize=8, color="#b35900")

    ranges = (maxs - mins) + 2.0 * pad
    ax.set_xlim(mins[0] - pad, maxs[0] + pad)
    ax.set_ylim(mins[1] - pad, maxs[1] + pad)
    ax.set_zlim(mins[2] - pad, maxs[2] + pad)
    try:
        ax.set_box_aspect(tuple(float(v) for v in np.maximum(ranges, 0.05)))
    except Exception:
        pass
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.view_init(elev=20, azim=-65)

    if all_frames:
        q_label = "Quest pose frames (dashed)"
        c_label = "Camera frames via T (solid)"
    else:
        key = frame_keys[0]
        q_label = f"Quest pose frame #{key} (dashed)"
        c_label = f"Camera frame #{key} via T (solid)"
    handles = [
        Line2D([0], [0], color="#222222", lw=3.0, linestyle="-",
               label="Quest tracking origin"),
        Line2D([0], [0], color="#444444", lw=2.2, linestyle="--", label=q_label),
        Line2D([0], [0], color="#000000", lw=2.9, linestyle="-", label=c_label),
        Line2D([0], [0], color="#ff7f0e", lw=1.2, linestyle=":", label="Camera rays to board"),
        Line2D([0], [0], color="#111111", lw=2.0, linestyle="-",
               label="Board (mean of samples)"),
        Line2D([0], [0], color="#888888", lw=0.9, linestyle="-",
               label="Board outline per sample"),
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=8, framealpha=0.88)
    ax.set_title(
        "Quest2eye verification (Quest tracking frame, raw SDK pose numbers used directly)\n"
        "Frame axes: X=red  Y=green  Z=blue   |   "
        f"samples={len(entries)}   RMS={data['rms_rotation_deg']:.2f} deg / "
        f"{data['rms_translation_mm']:.2f} mm",
        fontsize=10,
    )
    fig.tight_layout()

    saved: Path | None = None
    if save_path is not None:
        target = Path(save_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(target, dpi=150, bbox_inches="tight")
        saved = target
    if show:
        plt.show()
    else:
        plt.close(fig)
    return saved


def run_verify(
    session_dir: str | Path,
    result_path: str | Path | None = None,
    *,
    save_path: str | Path | None = None,
    no_show: bool = False,
    frame_sample: int | None = None,
    all_frames: bool = False,
    max_reproj_px: float = 2.0,
    html_path: str | Path | None = None,
) -> int:
    """CLI handler body for ``quest2eye.py verify``."""
    data = build_verification(
        session_dir, result_path, max_reproj_px=max_reproj_px
    )
    _log(f"[INFO] 验证会话：{data['session_dir']}")
    _log(f"[INFO] 转换矩阵来自：{data['result_path']}")
    if not data["matched_result_session"]:
        _log("[INFO] 结果不是由本会话产生的：按独立验证处理（使用当前会话全部有效样本）")
    _log(
        f"[INFO] 参与可视化样本：{len(data['samples'])} 个"
        + (
            f"（跳过 {len(data['skipped'])} 个）"
            if data["skipped"]
            else ""
        )
    )
    _log(
        "[INFO] 固定棋盘格在 Quest tracking-origin 下的散布："
        f"RMS {data['rms_rotation_deg']:.3f}° / {data['rms_translation_mm']:.2f} mm，"
        f"最大 {data['max_rotation_deg']:.3f}° / {data['max_translation_mm']:.2f} mm"
    )
    _log(
        "[INFO] 棋盘格角点位置散布："
        f"RMS {data['corner_rms_mm']:.2f} mm，最大 {data['corner_max_mm']:.2f} mm；"
        f"Quest 位姿坐标系到相机原点距离 {data['mount_translation_mm']:.1f} mm"
    )
    for dev in data["deviations"]:
        if dev["rotation_deg"] > 1.0 or dev["translation_mm"] > 5.0:
            _warn(
                f"样本 #{dev['sample_index']} 棋盘格残差偏大："
                f"{dev['rotation_deg']:.2f}° / {dev['translation_mm']:.2f} mm"
            )
    if (
        data["rms_rotation_deg"] > 1.0
        or data["rms_translation_mm"] > 5.0
        or data["corner_rms_mm"] > 5.0
    ):
        _warn(
            "棋盘格在各样本下没有很好重合（RMS 超过 1° / 5 mm）："
            "转换矩阵可能不正确，或采集时相机/Quest 被追踪物/棋盘格没有保持刚性固定"
        )
    for note in data["board_warnings"]:
        _warn(note)
    _log(
        "[INFO] 图中：虚线坐标轴=Quest 被追踪物位姿坐标系，实线坐标轴=由转换矩阵算出的"
        "相机坐标系（X 红 / Y 绿 / Z 蓝）；各样本重建出的棋盘格轮廓应重合，"
        "橙色射线应为相机指向棋盘格的视线方向。"
    )

    if html_path is not None:
        from .verify_html import write_verify_html

        saved_html = write_verify_html(data, html_path)
        _log(f"[OK] 交互式 HTML 三维可视化已保存：{saved_html}")

    interactive = (
        not no_show
        and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    )
    if interactive:
        try:
            import matplotlib

            backend = matplotlib.get_backend().lower()
            if backend in ("agg", "pdf", "ps", "svg", "cairo", "template", "pgf"):
                interactive = False
        except Exception:
            interactive = False
    target = Path(save_path) if save_path else None
    if not interactive and target is None:
        target = Path(data["session_dir"]) / "verify.png"
    saved = plot_verification(
        data,
        save_path=target,
        show=interactive,
        frame_sample=frame_sample,
        all_frames=all_frames,
    )
    if saved is not None:
        _log(f"[OK] 三维验证图已保存：{saved}")
    elif interactive and target is not None:
        _log(f"[OK] 三维验证图已保存：{target}")
    return 0
