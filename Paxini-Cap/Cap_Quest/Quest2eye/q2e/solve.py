"""Offline eye-in-hand solve from a Quest2eye capture session.

Pipeline
--------
1. Load ``session.json`` / ``samples.json`` (board corners + raw Quest pose).
2. Redo planar PnP with the session intrinsics and keep the IPPE candidates.
3. Solve AX = XB with OpenCV's methods and refine with Levenberg-Marquardt,
   switching ambiguous PnP candidates when another candidate fits the fixed
   board pose better.
4. Optionally drop outlier samples, then compute residuals, motion coverage,
   leave-one-out stability and warnings.
5. Write a self-describing result JSON.

The internal variable ``X`` is OpenCV's cam2gripper transform
``T_quest_cam`` (``p_quest = X @ p_cam``).  The headline output
``T_quest_to_cam`` is its inverse (``p_cam = T @ p_quest``), where ``p_quest``
are coordinates in the selected Quest tracked pose frame using the raw SDK
pose numbers directly (no axis flip).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Sequence

import numpy as np

from . import __version__
from . import board as board_mod
from . import geometry as geo
from .io_utils import (
    load_intrinsics,
    normalize_intrinsics,
    now_iso,
    read_json,
    sha256_file,
    write_json_atomic,
)

CONVENTIONS = {
    "matrix_meaning": "T_A_B maps coordinates expressed in frame B to frame A: p_A = R @ p_B + t.",
    "quest_pose": (
        "xrobotoolkit_sdk pose_xyzw = pose of the selected tracked body "
        "(controller / hand wrist joint / headset, see pose_source); metres, quaternion xyzw. "
        "Validated on real hardware: use the raw pose directly as a right-handed rigid "
        "transform Q = [[R(qx,qy,qz,qw), [x,y,z]],[0,0,0,1]] (standard quaternion-to-matrix "
        "formula, NO axis flip). Flipping Y mirrors the translations and breaks hand-eye "
        "translation consistency."
    ),
    "camera": "OpenCV camera frame: +X right, +Y down, +Z forward, right-handed.",
    "board": "Checkerboard frame from cv2 PnP: object points (i*square, j*square, 0) in metres.",
    "primary_T_quest_to_cam": (
        "Fixed rigid transform from the selected Quest tracked-pose frame to the camera frame: "
        "p_cam = T_quest_to_cam @ p_quest_pose_frame. It is the inverse of OpenCV's "
        "cam2gripper output from calibrateHandEye. To place the camera in the Quest tracking "
        "frame for a sample: T_origin_cam = Q @ T_cam_to_quest where "
        "Q = pose7_to_matrix(raw_pose) (raw numbers used directly)."
    ),
    "T_quest_sdk_to_cam": (
        "Compatibility alias equal to T_quest_to_cam (the raw SDK pose numbers are already "
        "the frame used directly; there is no handedness reflection)."
    ),
}


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def solve_session(
    session_dir: str | Path,
    *,
    out_path: str | Path | None = None,
    intrinsics_override: str | Path | None = None,
    max_reproj_px: float = 2.0,
    reject_outliers: bool = False,
    max_residual_deg: float = 2.0,
    max_residual_mm: float = 10.0,
    translation_scale_m: float = 0.1,
    jackknife: bool = True,
    methods: Sequence[str] = geo.HAND_EYE_METHODS,
) -> dict[str, Any]:
    session_path = Path(session_dir) / "session.json"
    samples_path = Path(session_dir) / "samples.json"
    _require(session_path.is_file(), f"找不到 {session_path}")
    _require(samples_path.is_file(), f"找不到 {samples_path}")
    session = read_json(session_path)
    samples_doc = read_json(samples_path)
    samples = (
        samples_doc.get("samples")
        if isinstance(samples_doc, dict)
        else samples_doc
    )
    _require(isinstance(samples, list), "samples.json 格式无效：缺少 samples 列表")

    spec = board_mod.BoardSpec.from_dict(session.get("board"))
    board_warnings = spec.warnings()

    # -- intrinsics --------------------------------------------------------
    if intrinsics_override:
        intr = load_intrinsics(intrinsics_override)
        intr_source = str(Path(intrinsics_override).resolve())
        intr_sha = sha256_file(intrinsics_override)
    else:
        snapshot = session.get("intrinsics")
        _require(
            isinstance(snapshot, dict),
            "session.json 缺少 intrinsics 快照；请重新 capture，或用 --intrinsics 指定。",
        )
        intr = normalize_intrinsics(snapshot, "session.json")
        intr_source = "session.json"
        intr_sha = sha256_file(session_path)
    K = intr["K"]
    dist = intr["dist"]
    if session.get("width") is not None and session.get("height") is not None:
        if (int(session["width"]), int(session["height"])) != (
            intr["width"],
            intr["height"],
        ):
            raise RuntimeError(
                "intrinsics 分辨率 "
                f"{intr['width']}x{intr['height']} 与采集分辨率 "
                f"{session['width']}x{session['height']} 不一致；内参不能跨分辨率使用。"
            )

    # -- samples -> PnP candidates ----------------------------------------
    entries: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    for fallback_index, sample in enumerate(samples):
        if not isinstance(sample, dict):
            skipped.append({"sample_index": fallback_index, "reason": "样本格式无效"})
            continue
        sample_index = sample.get("index", fallback_index)
        quest = sample.get("quest") or {}
        raw_pose = quest.get("raw_pose_xyzw")
        if not geo.is_valid_pose7(raw_pose):
            skipped.append(
                {"sample_index": sample_index, "reason": "Quest 位姿缺失或无效"}
            )
            continue
        board_info = sample.get("board") or {}
        corners_raw = board_info.get("corners_px")
        try:
            corners = np.asarray(corners_raw, dtype=np.float64).reshape(-1, 2)
        except (TypeError, ValueError):
            corners = np.zeros((0, 2))
        if corners.shape[0] != spec.corner_count:
            skipped.append(
                {
                    "sample_index": sample_index,
                    "reason": f"角点数量 {corners.shape[0]} != {spec.corner_count}",
                }
            )
            continue
        all_candidates = board_mod.pnp_candidates(corners, spec, K, dist)
        if not all_candidates:
            skipped.append({"sample_index": sample_index, "reason": "PnP 求解失败"})
            continue
        best_rms = all_candidates[0]["reproj_rms_px"]
        good = [c for c in all_candidates if c["reproj_rms_px"] <= max_reproj_px]
        if not good:
            skipped.append(
                {
                    "sample_index": sample_index,
                    "reason": (
                        f"PnP 重投影 RMS {best_rms:.3f} px > --max-reproj-px "
                        f"{max_reproj_px:g}"
                    ),
                    "reproj_rms_px": best_rms,
                }
            )
            continue
        try:
            Q = geo.quest_pose7_to_matrix(raw_pose)
        except ValueError as exc:
            skipped.append(
                {"sample_index": sample_index, "reason": f"Quest 位姿转换失败：{exc}"}
            )
            continue
        entries.append(
            {
                "sample_index": sample_index,
                "image": sample.get("image"),
                "Q": Q,
                "raw_pose_xyzw": list(raw_pose),
                "candidates": good,
                "all_candidate_count": len(all_candidates),
                "chosen": 0,
                "quest_skew_ms": quest.get("skew_ms"),
                "board_corners": corners,
            }
        )

    _require(
        len(entries) >= 3,
        f"可用样本只有 {len(entries)} 个（需要至少 3 个，建议 10~15 个）。"
        + (
            " 跳过原因：" + "; ".join(
                f"#{s['sample_index']}: {s['reason']}" for s in skipped
            )
            if skipped
            else ""
        ),
    )

    # -- solve with IPPE ambiguity resolution ------------------------------
    def solve_entries(items: list[dict[str, Any]]) -> tuple[dict[str, Any], list[np.ndarray], list[np.ndarray]]:
        Qs = [entry["Q"] for entry in items]
        Cs = [entry["candidates"][entry["chosen"]]["T_cam_board"] for entry in items]
        sol = geo.solve_hand_eye(
            Qs,
            Cs,
            methods=methods,
            translation_scale_m=translation_scale_m,
        )
        return sol, Qs, Cs

    sol, Qs, Cs = solve_entries(entries)
    X = sol["X"]
    ambiguity_switches: list[dict[str, Any]] = []
    seen_choices: set[tuple[int, ...]] = set()
    for _ in range(4):
        choice_key = tuple(entry["chosen"] for entry in entries)
        seen_choices.add(choice_key)
        spread = geo.pose_spread(X, Qs, Cs)
        W_mean = spread["reference_board_pose"]
        changed = False
        for entry_pos, entry in enumerate(entries):
            if len(entry["candidates"]) <= 1:
                continue

            def candidate_score(cand: dict[str, Any]) -> tuple[float, float, float]:
                W = entry["Q"] @ X @ cand["T_cam_board"]
                rot = geo.rotation_error_deg(W_mean[:3, :3], W[:3, :3])
                trans = float(np.linalg.norm(W[:3, 3] - W_mean[:3, 3]) * 1000.0)
                score = (rot / 1.0) ** 2 + (trans / 5.0) ** 2
                return score, rot, trans

            scores = [candidate_score(c) for c in entry["candidates"]]
            best = int(np.argmin([s[0] for s in scores]))
            chosen = entry["chosen"]
            if best == chosen:
                continue
            cur_score, cur_rot, cur_trans = scores[chosen]
            best_score = scores[best][0]
            if (
                (cur_rot > 0.5 or cur_trans > 2.0)
                and best_score < 0.5 * cur_score
            ):
                trial = choice_key[:entry_pos] + (best,) + choice_key[entry_pos + 1 :]
                if trial in seen_choices:
                    continue
                ambiguity_switches.append(
                    {
                        "sample_index": entry["sample_index"],
                        "from": chosen,
                        "to": best,
                        "before_rotation_deg": cur_rot,
                        "before_translation_mm": cur_trans,
                        "after_rotation_deg": scores[best][1],
                        "after_translation_mm": scores[best][2],
                    }
                )
                entry["chosen"] = best
                changed = True
        if not changed:
            break
        sol, Qs, Cs = solve_entries(entries)
        X = sol["X"]

    # -- optional outlier rejection ---------------------------------------
    active = list(range(len(entries)))
    dropped: list[dict[str, Any]] = []
    min_keep = min(len(entries), 4)
    if reject_outliers:
        while True:
            sol, Qs, Cs = solve_entries([entries[k] for k in active])
            spread = geo.pose_spread(sol["X"], Qs, Cs)
            worst_pos = -1
            worst_metric = -1.0
            worst_item: dict[str, Any] | None = None
            for pos, item in enumerate(spread["per_sample"]):
                rot = item["rotation_deg"]
                trans = item["translation_mm"]
                if rot > max_residual_deg or trans > max_residual_mm:
                    metric = max(rot / max_residual_deg, trans / max_residual_mm)
                    if metric > worst_metric:
                        worst_metric = metric
                        worst_pos = pos
                        worst_item = item
            if worst_item is None or len(active) <= min_keep:
                break
            entry_idx = active.pop(worst_pos)
            entry = entries[entry_idx]
            cand = entry["candidates"][entry["chosen"]]
            dropped.append(
                {
                    "sample_index": entry["sample_index"],
                    "rotation_deg": worst_item["rotation_deg"],
                    "translation_mm": worst_item["translation_mm"],
                    "reproj_rms_px": cand["reproj_rms_px"],
                }
            )
    sol, Qs, Cs = solve_entries([entries[k] for k in active])
    X = sol["X"]
    spread = geo.pose_spread(X, Qs, Cs)
    coverage = geo.motion_coverage(Qs)
    loo: dict[str, Any] | None = None
    if jackknife:
        loo = geo.leave_one_out(
            Qs,
            Cs,
            full_X=X,
            methods=methods,
            translation_scale_m=translation_scale_m,
        )

    # -- assemble outputs --------------------------------------------------
    T_q2c = geo.invert_transform(X)  # p_cam = T_q2c @ p_quest_pose_frame
    # The SDK pose is used directly as a right-handed transform, so these
    # compatibility aliases coincide with the primary matrices.
    T_sdk2cam = T_q2c.copy()
    T_cam2sdk = X.copy()
    _, quat_xyzw = geo.matrix_to_pose(T_q2c)

    per_sample_out: list[dict[str, Any]] = []
    for pos, item in enumerate(spread["per_sample"]):
        entry = entries[active[pos]]
        cand = entry["candidates"][entry["chosen"]]
        per_sample_out.append(
            {
                "sample_index": entry["sample_index"],
                "image": entry.get("image"),
                "rotation_deg": item["rotation_deg"],
                "translation_mm": item["translation_mm"],
                "reproj_rms_px": cand["reproj_rms_px"],
                "pnp_candidates": len(entry["candidates"]),
                "pnp_choice": entry["chosen"],
                "quest_skew_ms": entry.get("quest_skew_ms"),
            }
        )

    warnings: list[str] = []
    n_used = len(active)
    if skipped:
        warnings.append(
            f"有 {len(skipped)} 个样本被跳过（原因见 skipped_samples）"
        )
    if n_used < 6:
        warnings.append(f"有效样本只有 {n_used} 个（建议 ≥ 10~15 个不同姿态的样本）")
    if coverage["max_pair_rotation_deg"] < 15.0:
        warnings.append(
            f"样本间最大旋转仅 {coverage['max_pair_rotation_deg']:.1f}°"
            "（建议 ≥ 15~30°，并绕至少两个不平行的轴转动）"
        )
    if coverage["single_rotation_axis"] or coverage["axis_sv_ratio_2"] < 0.15:
        warnings.append(
            "相对旋转轴几乎平行（主要只绕一个轴转动），手眼旋转可能不可观；"
            "请补充绕其他轴（如俯仰、翻滚）的倾斜姿态"
        )
    if spread["rms_rotation_deg"] > 1.0:
        warnings.append(
            f"一致性残差 RMS 旋转 {spread['rms_rotation_deg']:.3f}° 超过 1° "
            "（G4 判据为 < 5 mm / 1°）"
        )
    if spread["rms_translation_mm"] > 5.0:
        warnings.append(
            f"一致性残差 RMS 平移 {spread['rms_translation_mm']:.2f} mm 超过 5 mm "
            "（G4 判据为 < 5 mm / 1°）"
        )
    if loo and (
        loo["max_rotation_deg"] > 2.0 or loo["max_translation_mm"] > 10.0
    ):
        warnings.append(
            "留一法稳定性偏差偏大：最大 "
            f"{loo['max_rotation_deg']:.2f}° / {loo['max_translation_mm']:.2f} mm；"
            "可能有离群样本或运动多样性不足"
        )
    if intr.get("rms_px") is not None and float(intr["rms_px"]) > 0.5:
        warnings.append(
            f"内参标定 RMS {float(intr['rms_px']):.3f} px 偏大（建议 < 0.3~0.5 px）"
        )
    warnings.extend(board_warnings)

    methods_out: dict[str, Any] = {}
    for name, data in sol["methods"].items():
        if data.get("ok"):
            Xi = data["X"]
            Tq2c_i = geo.invert_transform(Xi)
            methods_out[name] = {
                "ok": True,
                "T_quest_to_cam": Tq2c_i.tolist(),
                "rms_rotation_deg": data["rms_rotation_deg"],
                "rms_translation_mm": data["rms_translation_mm"],
                "cost": data["cost"],
            }
        else:
            methods_out[name] = {"ok": False, "error": data.get("error")}

    result: dict[str, Any] = {
        "tool": "quest2eye",
        "version": __version__,
        "kind": "quest_to_camera_hand_eye",
        "created_at": now_iso(),
        "session_dir": str(Path(session_dir).resolve()),
        "samples_total": len(samples),
        "samples_used": n_used,
        "used_sample_indices": [entries[k]["sample_index"] for k in active],
        "skipped_samples": skipped,
        "dropped_outliers": dropped,
        "ambiguity_switches": ambiguity_switches,
        "pose_source": session.get("pose_source"),
        "camera": session.get("camera"),
        "board": spec.to_dict(),
        "intrinsics": {
            "K": K.tolist(),
            "dist": dist.tolist(),
            "width": intr["width"],
            "height": intr["height"],
            "rms_px": intr.get("rms_px"),
            "source": intr_source,
            "sha256": intr_sha,
        },
        "conventions": CONVENTIONS,
        "T_quest_to_cam": T_q2c.tolist(),
        "T_cam_to_quest": X.tolist(),
        "T_quest_sdk_to_cam": T_sdk2cam.tolist(),
        "T_cam_to_quest_sdk": T_cam2sdk.tolist(),
        "R": T_q2c[:3, :3].tolist(),
        "t_m": T_q2c[:3, 3].tolist(),
        "quaternion_xyzw": quat_xyzw.tolist(),
        "quality": {
            "rms_rotation_deg": spread["rms_rotation_deg"],
            "rms_translation_mm": spread["rms_translation_mm"],
            "max_rotation_deg": spread["max_rotation_deg"],
            "max_translation_mm": spread["max_translation_mm"],
            "rms_within_5mm_1deg": bool(
                spread["rms_rotation_deg"] <= 1.0
                and spread["rms_translation_mm"] <= 5.0
            ),
            "per_sample": per_sample_out,
            "reference_board_pose_in_quest_rh": spread["reference_board_pose"].tolist(),
            "motion_coverage": coverage,
            "leave_one_out": loo,
            "warnings": warnings,
        },
        "solver": {
            "initial_method": sol["initial_method"],
            "refinement": sol["refinement"],
            "translation_scale_m": translation_scale_m,
            "methods": methods_out,
        },
        "inputs": {
            "session_sha256": sha256_file(session_path),
            "samples_sha256": sha256_file(samples_path),
        },
    }
    if out_path is not None:
        write_json_atomic(out_path, result)
    return result


def format_result_summary(result: dict[str, Any]) -> str:
    """Human-readable summary printed by the solve CLI."""
    quality = result["quality"]
    T = np.asarray(result["T_quest_to_cam"], dtype=np.float64)
    lines = [
        f"[OK] 标定完成：使用样本 {result['samples_used']} / {result['samples_total']}",
        "T_quest_to_cam（p_cam = T @ p_quest_pose_frame，单位米）:",
    ]
    for row in T:
        lines.append("  [" + ", ".join(f"{v:+.6f}" for v in row) + "]")
    lines.append(
        "质量：RMS 旋转 "
        f"{quality['rms_rotation_deg']:.3f}°，平移 {quality['rms_translation_mm']:.2f} mm；"
        f"最大 {quality['max_rotation_deg']:.3f}° / {quality['max_translation_mm']:.2f} mm"
    )
    loo = quality.get("leave_one_out")
    if loo:
        lines.append(
            "留一法稳定性：" f"最大 {loo['max_rotation_deg']:.3f}° / "
            f"{loo['max_translation_mm']:.2f} mm"
        )
    lines.append(
        "G4 判据（RMS < 5 mm / 1°）："
        + ("通过" if quality["rms_within_5mm_1deg"] else "未通过")
    )
    if result.get("dropped_outliers"):
        lines.append(
            "剔除离群样本："
            + ", ".join(f"#{d['sample_index']}" for d in result["dropped_outliers"])
        )
    if result.get("skipped_samples"):
        lines.append(f"跳过样本 {len(result['skipped_samples'])} 个（详见结果 JSON）")
    for warning in quality.get("warnings", []):
        lines.append(f"[WARN] {warning}")
    return "\n".join(lines)
