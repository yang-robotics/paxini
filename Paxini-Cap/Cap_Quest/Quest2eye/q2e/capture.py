"""Live camera capture for intrinsics and hand-eye calibration sessions."""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

from . import __version__
from . import board as board_mod
from . import camera as camera_mod
from . import geometry as geo
from . import quest_source
from .io_utils import (
    intrinsics_to_dict,
    now_iso,
    prepare_output_dir,
    read_json,
    sha256_file,
    write_json_atomic,
)

IMAGE_EXTENSIONS = (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff")
# Keys accepted by the preview window (space, Enter, s, c) and to quit (q, Esc).
CAPTURE_KEYS = (ord(" "), 10, 13, ord("s"), ord("c"))
QUIT_KEYS = (ord("q"), 27)


def log(message: str) -> None:
    print(message, flush=True)


def warn(message: str) -> None:
    print(f"[警告] {message}", file=sys.stderr, flush=True)


class TerminalTrigger(threading.Thread):
    """Read Enter presses from a TTY and expose capture requests."""

    def __init__(self) -> None:
        super().__init__(name="terminal-trigger", daemon=True)
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._pending = 0
        self.enabled = sys.stdin.isatty()

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                line = sys.stdin.readline()
            except (OSError, ValueError):
                break
            if line == "" or self._stop_event.is_set():
                break
            if line.strip().lower() in ("", "c", "s", "capture"):
                self.request()

    def request(self) -> None:
        with self._lock:
            self._pending += 1

    def has_pending(self) -> bool:
        with self._lock:
            return self._pending > 0

    def take(self) -> bool:
        with self._lock:
            if self._pending > 0:
                self._pending -= 1
                return True
            return False

    def stop(self) -> None:
        self._stop_event.set()


class StabilityTracker:
    """Track corner stability over ``settle_s`` seconds."""

    def __init__(self, settle_s: float, stable_px: float) -> None:
        self.settle_s = max(0.0, float(settle_s))
        self.stable_px = max(0.0, float(stable_px))
        self.prev: np.ndarray | None = None
        self.since: float | None = None
        self.last_move: float | None = None

    def reset(self) -> None:
        self.prev = None
        self.since = None
        self.last_move = None

    def update(self, corners: np.ndarray | None, now: float) -> tuple[bool, float | None]:
        if corners is None:
            self.reset()
            return False, None
        if self.prev is not None and self.prev.shape == corners.shape:
            # Median (not mean) so one or two noisy corners cannot keep the
            # whole board permanently "unstable".
            move = float(np.median(np.linalg.norm(corners - self.prev, axis=1)))
        else:
            move = float("inf")
        self.prev = corners.copy()
        self.last_move = move
        if move <= self.stable_px:
            if self.since is None:
                self.since = now
            stable = (now - self.since) >= self.settle_s
        else:
            self.since = None
            stable = False
        return stable, move


class Preview:
    """Optional OpenCV preview window that degrades gracefully when headless."""

    def __init__(self, enabled: bool, title: str, display_width: int = 960) -> None:
        self.title = title
        self.display_width = display_width
        self.cv2: Any = None
        self.ok = False
        if not enabled:
            return
        import cv2

        try:
            cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(
                self.title,
                display_width,
                max(200, int(round(display_width * 9 / 16))),
            )
            try:
                cv2.moveWindow(self.title, 40, 40)
            except cv2.error:
                pass
        except cv2.error as exc:
            warn(f"无法创建预览窗口（{exc}），改用无预览模式")
            return
        self.cv2 = cv2
        self.ok = True

    def show(
        self,
        frame: np.ndarray,
        spec: board_mod.BoardSpec,
        corners: np.ndarray | None,
        lines: list[str],
    ) -> int:
        """Draw overlay and return the pressed key (or -1 when disabled)."""
        if not self.ok:
            return -1
        cv2 = self.cv2
        img = frame.copy()
        if corners is not None:
            cv2.drawChessboardCorners(
                img,
                (spec.cols, spec.rows),
                corners.astype(np.float32).reshape(-1, 1, 2),
                True,
            )
        for i, text in enumerate(lines):
            cv2.putText(
                img,
                text,
                (12, 28 + 24 * i),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
        height, width = img.shape[:2]
        if width > self.display_width:
            scale = self.display_width / float(width)
            img = cv2.resize(
                img,
                (self.display_width, max(1, int(round(height * scale)))),
                interpolation=cv2.INTER_AREA,
            )
        try:
            cv2.imshow(self.title, img)
            key = cv2.waitKey(1) & 0xFF
            # Some OpenCV/GTK builds return -1 from WND_PROP_VISIBLE even while
            # the window is on screen; only an explicit 0 means "user closed it".
            visible = cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE)
            if visible == 0.0:
                return 27
            return int(key)
        except cv2.error:
            self.ok = False
            return 27

    def close(self) -> None:
        if self.ok:
            try:
                self.cv2.destroyWindow(self.title)
                self.cv2.waitKey(1)
            except Exception:
                pass
            self.ok = False


def _save_png(frame: np.ndarray, path: Path) -> None:
    import cv2

    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(path), frame, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
        raise RuntimeError(f"写入图像失败：{path}")


def _manual_input_required_message() -> str:
    return (
        "当前没有图形预览且 stdin 不是交互终端，无法等待按键。"
        "请加 --auto 自动采集，或加 --preview on 打开窗口后按空格采集。"
    )


# ---------------------------------------------------------------------------
# intrinsics calibration
# ---------------------------------------------------------------------------


def _build_intrinsics_document(
    spec: board_mod.BoardSpec,
    result: dict[str, Any],
    views: list[dict[str, Any]],
    *,
    camera: dict[str, Any] | None,
    capture: dict[str, Any] | None,
) -> dict[str, Any]:
    calibrated_views = []
    for pos, original_index in enumerate(result["kept_indices"]):
        view = views[original_index]
        calibrated_views.append(
            {
                "image": view.get("image"),
                "reproj_rms_px": result["per_view_rms_px"][pos],
                "captured_at": view.get("captured_at"),
            }
        )
    width, height = result["image_size"]
    return {
        "tool": "quest2eye",
        "version": __version__,
        "kind": "camera_intrinsics",
        "created_at": now_iso(),
        "camera": camera,
        "capture": capture,
        "width": int(width),
        "height": int(height),
        "image_size": [int(width), int(height)],
        "board": spec.to_dict(),
        "K": np.asarray(result["K"], dtype=np.float64).tolist(),
        "dist": np.asarray(result["dist"], dtype=np.float64).tolist(),
        "rms_px": float(result["rms_px"]),
        "per_view_rms_px": [float(v) for v in result["per_view_rms_px"]],
        "views": calibrated_views,
        "dropped_views": result["dropped_views"],
    }


def _print_intrinsics_summary(document: dict[str, Any], path: Path) -> None:
    K = np.asarray(document["K"], dtype=np.float64)
    dist = np.asarray(document["dist"], dtype=np.float64)
    per = document.get("per_view_rms_px") or [0.0]
    log(
        f"[OK] 内参标定完成：{len(document['views'])} 个视图，"
        f"RMS {document['rms_px']:.4f} px（单视图 {min(per):.3f}~{max(per):.3f} px）"
    )
    log(
        f"     fx={K[0,0]:.3f} fy={K[1,1]:.3f} cx={K[0,2]:.3f} cy={K[1,2]:.3f} "
        f"dist=[{', '.join(f'{v:+.5f}' for v in dist)}]"
    )
    if document["rms_px"] > 0.5:
        warn(
            "内参 RMS > 0.5 px，建议重新采集更清晰的棋盘格视图"
            "（覆盖画面四角与中心，并有明显倾斜）"
        )
    if len(document["views"]) < 10:
        warn(f"内参视图只有 {len(document['views'])} 个，建议 10~20 个")
    log(f"    已写入：{path}")


def run_intrinsics_capture(
    device: camera_mod.CameraDevice,
    spec: board_mod.BoardSpec,
    out_dir: str | Path,
    *,
    width: int = 1280,
    height: int = 720,
    fps: int = 30,
    pixel_format: str = "MJPG",
    preview_mode: str = "on",
    auto: bool = False,
    max_views: int = 20,
    settle_s: float = 0.3,
    stable_px: float = 1.5,
    min_move_px: float = 25.0,
    min_interval_s: float = 0.4,
    duration_s: float = 0.0,
    reject_outliers: bool = False,
    overwrite: bool = False,
    confirm: bool = True,
) -> int:
    """Capture checkerboard views live and calibrate camera intrinsics.

    In manual preview mode (``confirm=True``, not ``--auto``) pressing the
    capture key freezes the candidate frame; the user then confirms with
    Enter/y (saved) or rejects with n (discarded).  ``--no-confirm`` and
    headless/auto modes save immediately.
    """
    import cv2

    spec.validate()
    for note in spec.warnings():
        warn(note)
    preview_on = camera_mod.preview_enabled(preview_mode)
    out_path = prepare_output_dir(out_dir, overwrite=overwrite)
    images_dir = out_path / "images"
    images_dir.mkdir(parents=True, exist_ok=True)

    capture, cam_info = camera_mod.open_camera(
        device.path, width, height, fps, pixel_format
    )
    log(
        f"[INFO] 相机：{device.short_text()} → {cam_info['width']}x{cam_info['height']} "
        f"@ {cam_info['fps']:.1f} fps ({cam_info['fourcc']})"
    )
    log(
        f"[INFO] 棋盘格：{spec.cols}x{spec.rows} 内角点，方格 {spec.square_m:g} m，"
        f"检测器 {spec.detector}"
    )

    preview = Preview(preview_on, "Quest2eye - intrinsics")
    if preview_on and not preview.ok:
        log("[INFO] 预览不可用，继续无预览采集")
    trig = TerminalTrigger()
    if not auto and not preview.ok and not trig.enabled:
        preview.close()
        capture.release()
        raise RuntimeError(_manual_input_required_message())
    confirm_active = bool(confirm and not auto and preview.ok)
    if auto:
        log(f"[INFO] 自动采集模式：移动棋盘格覆盖画面不同位置/角度，最多 {max_views} 个视图")
    elif preview.ok:
        if confirm_active:
            log(
                "[INFO] 手动采集：在预览窗口按 空格 / Enter 选出候选帧（窗口需先点击获得焦点），"
                "然后在画面里按 Enter/y 确认保存、n 放弃重拍、q/Esc 退出；"
                f"最多 {max_views} 个视图"
            )
        else:
            log(
                "[INFO] 手动采集：在预览窗口按 空格 / Enter 拍摄（窗口需先点击获得焦点），"
                f"也可在本终端按 Enter；q / Esc 结束；最多 {max_views} 个视图"
            )
    else:
        log(f"[INFO] 手动采集：在本终端按 Enter 拍摄，最多 {max_views} 个视图（q / Ctrl+C 结束）")
    if trig.enabled:
        trig.start()
    stab = StabilityTracker(settle_s, stable_px)
    views: list[dict[str, Any]] = []
    view_size: tuple[int, int] | None = None
    last_board_time: float | None = None
    last_corners: np.ndarray | None = None
    last_capture_time = -1e9
    flash_until = 0.0
    flash_text = ""
    ignore_capture_until = 0.0
    pending_view: dict[str, Any] | None = None
    start = time.monotonic()
    deadline = start + duration_s if duration_s > 0 else None
    last_good = time.monotonic()
    status = "completed"

    def save_view(
        view_frame: np.ndarray,
        view_corners: np.ndarray,
        view_width: int,
        view_height: int,
        view_ts: int,
        captured_at: str,
        now_s: float,
    ) -> int:
        index = len(views)
        rel = f"images/{index:04d}.png"
        _save_png(view_frame, out_path / rel)
        views.append(
            {
                "index": index,
                "image": rel,
                "corners_px": view_corners.tolist(),
                "width": int(view_width),
                "height": int(view_height),
                "captured_at": captured_at,
                "host_monotonic_ns": int(view_ts),
            }
        )
        nonlocal view_size, last_corners, last_capture_time
        if view_size is None:
            view_size = (view_width, view_height)
        last_corners = view_corners.copy()
        last_capture_time = now_s
        log(f"[CAPTURE] 内参视图 #{index} → {rel}")
        return index

    try:
        while True:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                status = "duration_reached"
                break
            if pending_view is not None:
                # Frozen candidate frame: wait for visual confirmation.
                # A terminal Enter pressed now also confirms; any extra queued
                # triggers are dropped so they cannot freeze the next frame.
                terminal_confirm = trig.take()
                while trig.take():
                    pass
                lines = [
                    f"INTRINSICS  views {len(views)}/{max_views}  [{spec.cols}x{spec.rows}]",
                    f"CANDIDATE view #{len(views)}   board: OK   corners: {spec.corner_count}",
                    "SAVE this view?",
                    "Enter / y: SAVE      n: discard & retake      q / ESC: quit",
                    "(terminal Enter also saves)",
                ]
                key = preview.show(
                    pending_view["frame"], spec, pending_view["corners"], lines
                )
                if key in (10, 13, ord("y"), ord("Y")) or terminal_confirm:
                    index = save_view(
                        pending_view["frame"],
                        pending_view["corners"],
                        pending_view["width"],
                        pending_view["height"],
                        pending_view["host_monotonic_ns"],
                        pending_view["captured_at"],
                        time.monotonic(),
                    )
                    pending_view = None
                    flash_until = time.monotonic() + 1.0
                    flash_text = f"SAVED view #{index}"
                    ignore_capture_until = time.monotonic() + 0.35
                    while trig.take():
                        pass
                    if len(views) >= max_views:
                        status = "max_views_reached"
                        break
                elif key in (ord("n"), ord("N"), 8, 127):
                    log("[INFO] 已放弃该候选视图，请重新取景后再按拍摄键")
                    pending_view = None
                    stab.reset()
                    ignore_capture_until = time.monotonic() + 0.35
                    while trig.take():
                        pass
                elif key in QUIT_KEYS:
                    status = "stopped_by_user"
                    break
                time.sleep(0.02)
                continue
            ok, frame, ts = camera_mod.read_frame_timed(capture)
            if not ok or frame is None:
                if time.monotonic() - last_good > 5.0:
                    raise RuntimeError("连续 5 秒读不到相机画面，请检查 USB 连接/带宽")
                time.sleep(0.02)
                continue
            last_good = time.monotonic()
            now = time.monotonic()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners = board_mod.detect_chessboard(gray, spec)
            if corners is not None:
                stable, move = stab.update(corners, now)
                last_board_time = now
            else:
                # Tolerate a brief missed detection; reset after 0.35 s without board.
                if last_board_time is not None and now - last_board_time > 0.35:
                    stab.reset()
                stable, move = False, None
            frame_h, frame_w = frame.shape[:2]

            pending = trig.has_pending()
            want_capture = False
            key_capture = False
            if corners is not None and stable:
                if view_size is not None and (frame_w, frame_h) != view_size:
                    warn("相机画面尺寸变化，跳过本次采集")
                elif auto and len(views) < max_views and (
                    now - last_capture_time >= min_interval_s
                ):
                    if last_corners is None:
                        want_capture = True
                    else:
                        move_from_last = float(
                            np.mean(np.linalg.norm(corners - last_corners, axis=1))
                        )
                        if move_from_last >= min_move_px:
                            want_capture = True
            if preview.ok:
                if move is None:
                    move_info = ""
                elif not np.isfinite(move):
                    move_info = f"  (move=--  limit {stable_px:g}px, hold {settle_s:g}s)"
                else:
                    move_info = (
                        f"  (move={move:.2f}px  limit {stable_px:g}px, "
                        f"hold {settle_s:g}s)"
                    )
                lines = [
                    f"INTRINSICS  views {len(views)}/{max_views}  [{spec.cols}x{spec.rows}]",
                    "board: "
                    + (
                        f"OK {spec.detector}"
                        if corners is not None
                        else "not found (check camera view / board spec)"
                    ),
                    "stable: " + ("YES" if stable else "no") + move_info,
                    (
                        "AUTO capture   q/ESC: quit"
                        if auto
                        else (
                            "SPACE/Enter: pick candidate   q/ESC: quit"
                            if confirm_active
                            else "SPACE/Enter: capture   q/ESC: quit"
                        )
                    ),
                ]
                if now < flash_until:
                    lines.append(flash_text)
                key = preview.show(frame, spec, corners, lines)
                if key in CAPTURE_KEYS:
                    if now >= ignore_capture_until:
                        key_capture = True
                elif key in QUIT_KEYS:
                    status = "stopped_by_user"
                    break
            if now < ignore_capture_until:
                # Cooldown after a save/discard: swallow held-key repeats and
                # stale terminal triggers instead of freezing the next frame.
                while trig.take():
                    pass
                pending = False
                key_capture = False
            if (
                not want_capture
                and (pending or key_capture)
                and corners is not None
                and stable
                and (view_size is None or (frame_w, frame_h) == view_size)
            ):
                want_capture = True
            if want_capture:
                # Drop any queued triggers so a rapid double Enter cannot
                # immediately freeze another frame.
                while trig.take():
                    pass
                if confirm_active:
                    pending_view = {
                        "frame": frame.copy(),
                        "corners": corners.copy(),
                        "width": int(frame_w),
                        "height": int(frame_h),
                        "host_monotonic_ns": int(ts),
                        "captured_at": now_iso(),
                    }
                    log(
                        "[INFO] 候选帧已冻结：在预览窗口按 Enter / y 确认保存"
                        "（终端 Enter 也可），n 放弃重拍，q / Esc 退出"
                    )
                    continue
                index = save_view(
                    frame, corners, frame_w, frame_h, ts, now_iso(), now
                )
                flash_until = now + 1.0
                flash_text = f"SAVED view #{index}"
                ignore_capture_until = time.monotonic() + 0.35
                while trig.take():
                    pass
                if len(views) >= max_views:
                    status = "max_views_reached"
                    break
    except KeyboardInterrupt:
        status = "stopped_by_user"
        log("\n[INFO] 收到 Ctrl+C，结束采集并尝试标定 ...")
    finally:
        trig.stop()
        capture.release()
        preview.close()

    # Save raw views so an interrupted / short session can be inspected.
    write_json_atomic(
        out_path / "views.json",
        {
            "tool": "quest2eye",
            "version": __version__,
            "kind": "intrinsics_views",
            "created_at": now_iso(),
            "status": status,
            "board": spec.to_dict(),
            "camera": device.to_dict(),
            "capture": cam_info,
            "views": views,
        },
    )

    if len(views) < 3:
        warn(
            f"只采集到 {len(views)} 个有效棋盘格视图，无法标定内参（至少需要 3 个，建议 10~20 个）。"
            f"图像和 views.json 已保存在 {out_path}"
        )
        return 1
    objpoints = [spec.object_points() for _ in views]
    imgpoints = [np.asarray(v["corners_px"], dtype=np.float64) for v in views]
    assert view_size is not None
    try:
        result = board_mod.calibrate_intrinsics(
            objpoints,
            imgpoints,
            view_size,
            reject_outliers=reject_outliers,
        )
    except RuntimeError as exc:
        warn(f"内参标定失败：{exc}")
        return 1
    if result["dropped_views"]:
        log(
            "[INFO] 剔除离群视图："
            + ", ".join(
                f"#{d['index']} ({d['reproj_rms_px']:.3f} px)"
                for d in result["dropped_views"]
            )
        )
    document = _build_intrinsics_document(
        spec, result, views, camera=device.to_dict(), capture=cam_info
    )
    out_file = out_path / "intrinsics.json"
    write_json_atomic(out_file, document)
    _print_intrinsics_summary(document, out_file)
    return 0


def run_intrinsics_from_images(
    images_path: str | Path,
    spec: board_mod.BoardSpec,
    out_file: str | Path,
    *,
    reject_outliers: bool = False,
) -> int:
    """Calibrate intrinsics from an existing image folder or capture session."""
    import cv2

    spec.validate()
    for note in spec.warnings():
        warn(note)
    root = Path(images_path)
    if not root.exists():
        raise RuntimeError(f"图像路径不存在：{root}")
    session_board_info = None
    if root.is_dir():
        session_file = root / "session.json"
        if session_file.is_file():
            try:
                session = read_json(session_file)
                session_board = board_mod.BoardSpec.from_dict(session.get("board"))
                session_board_info = session_board.to_dict()
                if session_board.to_dict() != spec.to_dict():
                    warn(
                        "传入的棋盘格参数 "
                        f"{spec.to_dict()} 与 session.json 的 {session_board_info} 不一致，"
                        "按传入参数继续"
                    )
            except Exception as exc:
                warn(f"读取 {session_file} 失败：{exc}")
        images_root = root / "images" if (root / "images").is_dir() else root
    else:
        images_root = root
    if images_root.is_dir():
        files = sorted(
            p
            for p in images_root.iterdir()
            if p.is_file() and p.suffix.lower() in IMAGE_EXTENSIONS
        )
    else:
        files = [images_root] if images_root.suffix.lower() in IMAGE_EXTENSIONS else []
    if not files:
        raise RuntimeError(f"目录里没有图像文件（{', '.join(IMAGE_EXTENSIONS)}）：{images_root}")

    views: list[dict[str, Any]] = []
    objpoints: list[np.ndarray] = []
    imgpoints: list[np.ndarray] = []
    image_size: tuple[int, int] | None = None
    skipped = 0
    for path in files:
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            warn(f"无法读取图像：{path}")
            skipped += 1
            continue
        corners = board_mod.detect_chessboard(gray, spec)
        if corners is None:
            warn(f"未检测到棋盘格：{path}")
            skipped += 1
            continue
        h, w = gray.shape[:2]
        if image_size is None:
            image_size = (w, h)
        elif (w, h) != image_size:
            warn(f"图像尺寸 {w}x{h} 与首张 {image_size[0]}x{image_size[1]} 不同，跳过：{path}")
            skipped += 1
            continue
        views.append(
            {
                "image": str(path.resolve()),
                "corners_px": corners.tolist(),
                "width": int(w),
                "height": int(h),
                "captured_at": None,
                "host_monotonic_ns": None,
            }
        )
        objpoints.append(spec.object_points())
        imgpoints.append(corners)
    if len(views) < 3:
        raise RuntimeError(
            f"只有 {len(views)} 张图像检测到棋盘格（跳过 {skipped} 张），至少需要 3 张，建议 10~20 张"
        )
    assert image_size is not None
    result = board_mod.calibrate_intrinsics(
        objpoints, imgpoints, image_size, reject_outliers=reject_outliers
    )
    if result["dropped_views"]:
        log(
            "[INFO] 剔除离群视图："
            + ", ".join(
                f"#{d['index']} ({d['reproj_rms_px']:.3f} px)"
                for d in result["dropped_views"]
            )
        )
    document = _build_intrinsics_document(
        spec, result, views, camera=None, capture=None
    )
    document["images_source"] = str(root.resolve())
    if session_board_info is not None:
        document["session_board"] = session_board_info
    out_target = Path(out_file)
    write_json_atomic(out_target, document)
    _print_intrinsics_summary(document, out_target)
    return 0


# ---------------------------------------------------------------------------
# hand-eye capture session
# ---------------------------------------------------------------------------


def _resolve_pose_side(
    pose_source: str,
    pose_side: str,
    device: camera_mod.CameraDevice,
) -> tuple[str, str | None, str]:
    base_probe = pose_source.strip().lower()
    if base_probe in ("head", "headset"):
        return quest_source.normalize_pose_source("head", None)
    side = pose_side
    if side == "auto":
        if device.glove_side in ("left", "right"):
            side = device.glove_side
            log(
                f"[INFO] --pose-side auto：相机属于{'左' if side == 'left' else '右'}手套，"
                f"位姿侧解析为 {side}"
            )
        else:
            side = "right"
            warn("相机不是 PXCap3 腕部相机且 --pose-side auto，默认按右侧手柄/手部处理")
    return quest_source.normalize_pose_source(pose_source, side)


def run_hand_eye_capture(
    device: camera_mod.CameraDevice,
    spec: board_mod.BoardSpec,
    intrinsics: dict[str, Any],
    out_dir: str | Path,
    *,
    pose_source: str = "controller",
    pose_side: str = "auto",
    quest_rate_hz: float = 120.0,
    quest_timeout_s: float = 30.0,
    max_pose_age_ms: float = 100.0,
    fps: int = 30,
    pixel_format: str = "MJPG",
    preview_mode: str = "on",
    auto: bool = False,
    max_samples: int = 20,
    settle_s: float = 0.3,
    stable_px: float = 1.5,
    min_rotation_deg: float = 5.0,
    min_translation_mm: float = 20.0,
    min_interval_s: float = 0.2,
    max_reproj_px: float = 2.0,
    duration_s: float = 0.0,
    overwrite: bool = False,
) -> int:
    """Capture paired (camera image, Quest pose) samples for hand-eye solving."""
    import cv2

    spec.validate()
    for note in spec.warnings():
        warn(note)
    preview_on = camera_mod.preview_enabled(preview_mode)
    base, side, canonical = _resolve_pose_side(pose_source, pose_side, device)

    out_path = prepare_output_dir(out_dir, overwrite=overwrite)
    images_dir = out_path / "images"
    images_dir.mkdir(parents=True, exist_ok=True)
    width = int(intrinsics["width"])
    height = int(intrinsics["height"])
    K = np.asarray(intrinsics["K"], dtype=np.float64)
    dist = np.asarray(intrinsics["dist"], dtype=np.float64)

    session: dict[str, Any] = {
        "tool": "quest2eye",
        "version": __version__,
        "kind": "hand_eye_capture_session",
        "created_at": now_iso(),
        "updated_at": now_iso(),
        "status": "capturing",
        "board": spec.to_dict(),
        "intrinsics": {
            **intrinsics_to_dict(intrinsics),
            "source_path": intrinsics.get("path"),
            "sha256": (
                sha256_file(intrinsics["path"])
                if intrinsics.get("path") and Path(intrinsics["path"]).is_file()
                else None
            ),
        },
        "pose_source": {
            "requested": pose_source,
            "side_requested": pose_side,
            "resolved": canonical,
            "canonical": canonical,
            "rate_hz": float(quest_rate_hz),
        },
        "width": width,
        "height": height,
        "samples": 0,
    }
    samples_doc = {"tool": "quest2eye", "version": __version__, "kind": "hand_eye_samples", "samples": []}
    samples: list[dict[str, Any]] = []

    capture = None
    poller: quest_source.QuestPoller | None = None
    preview = Preview(preview_on, "Quest2eye - hand-eye")
    if preview_on and not preview.ok:
        log("[INFO] 预览不可用，继续无预览采集")
    trig = TerminalTrigger()
    if not auto and not preview.ok and not trig.enabled:
        preview.close()
        raise RuntimeError(_manual_input_required_message())
    status = "completed"
    start = time.monotonic()
    deadline = start + duration_s if duration_s > 0 else None
    last_good = time.monotonic()
    try:
        capture, cam_info = camera_mod.open_camera(
            device.path, width, height, fps, pixel_format
        )
        actual = (cam_info["actual_frame_shape"][0], cam_info["actual_frame_shape"][1])
        if actual != (width, height):
            raise RuntimeError(
                f"相机实际分辨率 {actual[0]}x{actual[1]} 与内参标定分辨率 "
                f"{width}x{height} 不一致；请重标内参或修正相机参数。"
            )
        session["camera"] = {
            "profile": device.to_dict(),
            "capture": cam_info,
        }
        session["width"], session["height"] = int(actual[0]), int(actual[1])
        write_json_atomic(out_path / "session.json", session)
        write_json_atomic(out_path / "samples.json", samples_doc)
        log(
            f"[INFO] 相机：{device.short_text()} → {actual[0]}x{actual[1]} "
            f"@ {cam_info['fps']:.1f} fps ({cam_info['fourcc']})"
        )
        log(
            f"[INFO] 棋盘格：{spec.cols}x{spec.rows} 内角点，方格 {spec.square_m:g} m，"
            f"检测器 {spec.detector}"
        )
        log(
            f"[INFO] Quest 位姿源：{canonical}；内参来自 {intrinsics.get('path') or 'session'}，"
            f"内参 RMS {intrinsics.get('rms_px')}"
        )
        poller = quest_source.open_quest_poller(
            base,
            side,
            rate_hz=quest_rate_hz,
            ready_timeout_s=quest_timeout_s,
            wait_ready=False,
        )
        log(
            "[INFO] 正在等待有效 Quest 位姿"
            + (f"（最多 {quest_timeout_s:g} 秒）" if quest_timeout_s > 0 else "（不限时）")
            + "：预览窗口已打开，请佩戴/唤醒头显并确认 APK 的 Tracking/Send 已开启"
        )
        if auto:
            log(
                "[INFO] 自动采集模式：保持棋盘格在画面中，移动/倾斜设备，"
                f"会自动采集姿态变化 ≥ {min_rotation_deg:g}° 或 ≥ {min_translation_mm:g} mm 的样本，"
                f"最多 {max_samples} 个"
            )
        elif preview.ok:
            log(
                "[INFO] 手动采集：摆好姿态并保持稳定后，在预览窗口按 空格 / Enter"
                "（窗口需先点击获得焦点），或在本终端按 Enter；q / Esc 结束；"
                f"最多 {max_samples} 个样本"
            )
        else:
            log(f"[INFO] 手动采集：在本终端按 Enter 采集，最多 {max_samples} 个样本（q / Ctrl+C 结束）")
        if trig.enabled:
            trig.start()
        flash_until = 0.0
        flash_text = ""
        ignore_capture_until = 0.0
        stab = StabilityTracker(settle_s, stable_px)
        last_board_time: float | None = None
        quest_wait_start = time.monotonic()
        quest_seen_valid = False
        last_C: np.ndarray | None = None
        last_capture_time = -1e9
        max_age_s = max_pose_age_ms / 1000.0
        last_status_print: dict[str, float] = {}

        def throttled_warn(key: str, text: str) -> None:
            now_s = time.monotonic()
            if now_s - last_status_print.get(key, -1e9) > 5.0:
                last_status_print[key] = now_s
                warn(text)

        while True:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                status = "duration_reached"
                break
            ok, frame, ts = camera_mod.read_frame_timed(capture)
            if not ok or frame is None:
                if time.monotonic() - last_good > 5.0:
                    raise RuntimeError("连续 5 秒读不到相机画面，请检查 USB 连接/带宽")
                time.sleep(0.02)
                continue
            last_good = time.monotonic()
            now = time.monotonic()
            frame_h, frame_w = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners = board_mod.detect_chessboard(gray, spec)
            if corners is not None:
                stable, move = stab.update(corners, now)
                last_board_time = now
            else:
                if last_board_time is not None and now - last_board_time > 0.35:
                    stab.reset()
                stable, move = False, None
            cands = (
                board_mod.pnp_candidates(corners, spec, K, dist)
                if corners is not None
                else []
            )
            pnp = cands[0] if cands else None
            pnp_ok = pnp is not None and pnp["reproj_rms_px"] <= max_reproj_px
            hit = poller.nearest(ts, max_age_s=max_age_s)
            quest_sample = hit[0] if hit else None
            skew_ms = hit[1] if hit else None
            if quest_sample is not None:
                if not quest_seen_valid:
                    quest_seen_valid = True
                    log("[INFO] 已收到有效 Quest 位姿，可以开始采集")
            elif (
                not quest_seen_valid
                and quest_timeout_s > 0
                and now - quest_wait_start > quest_timeout_s
            ):
                raise quest_source.QuestSourceError(
                    f"Quest 位姿源 {canonical} 在 {quest_timeout_s:g} 秒内没有有效位姿"
                    f"（收到 {poller.samples_total} 条样本，有效 {poller.valid_samples} 条）。"
                    "头显未佩戴/休眠时 Quest 会停止追踪：请佩戴并保持头显唤醒，"
                    "确认 APK 在前台且 Tracking/Send 已开启；也可用 pose-check 检查，"
                    "或增大 --quest-timeout / 设为 0 不限时。"
                )
            usable = (
                corners is not None
                and pnp_ok
                and stable
                and quest_sample is not None
            )

            # One-shot manual trigger: consume any queued terminal Enter now so
            # a key press only acts on this frame (no delayed/queued capture).
            pending = trig.has_pending()
            while trig.take():
                pass
            key_capture = False
            if preview.ok:
                if quest_sample is not None:
                    pose_text = f"skew {skew_ms:+.1f}ms"
                elif not quest_seen_valid:
                    pose_text = "wait (wear headset, Tracking/Send?)"
                else:
                    pose_text = "wait"
                if last_C is not None and pnp is not None:
                    T_rel = last_C @ geo.invert_transform(pnp["T_cam_board"])
                    move_text = (
                        f"move {geo.rotation_angle_deg(T_rel[:3, :3]):.1f}deg "
                        f"{float(np.linalg.norm(T_rel[:3, 3]) * 1000.0):.0f}mm"
                    )
                else:
                    move_text = "move --"
                lines = [
                    f"HAND-EYE  {canonical}  samples {len(samples)}/{max_samples}",
                    "board: "
                    + (
                        f"OK rms={pnp['reproj_rms_px']:.2f}px"
                        if pnp is not None
                        else "not found"
                    )
                    + ("  (reproj high)" if pnp is not None and not pnp_ok else ""),
                    f"quest: {pose_text}   stable: {'YES' if stable else 'no'}"
                    + (
                        f"  (move={move:.2f}px/{stable_px:g}px)"
                        if move is not None and np.isfinite(move)
                        else ""
                    ),
                    move_text
                    + f"   need >= {min_rotation_deg:g}deg or {min_translation_mm:g}mm",
                    (
                        "AUTO capture; SPACE/Enter also captures   q/ESC: quit"
                        if auto
                        else "SPACE/Enter: capture   q/ESC: quit"
                    ),
                ]
                if now < flash_until:
                    lines.append(flash_text)
                key = preview.show(frame, spec, corners, lines)
                if key in CAPTURE_KEYS:
                    if now >= ignore_capture_until:
                        key_capture = True
                elif key in QUIT_KEYS:
                    status = "stopped_by_user"
                    break

            manual_request = (pending or key_capture) and now >= ignore_capture_until
            if manual_request and not usable:
                if corners is None:
                    throttled_warn(
                        "manual_no_board",
                        "未检测到棋盘格，本次按键未采集（先让棋盘格完整入画）",
                    )
                elif pnp is not None and not pnp_ok:
                    throttled_warn(
                        "manual_high_reproj",
                        f"棋盘格重投影 RMS {pnp['reproj_rms_px']:.2f} px > "
                        f"{max_reproj_px:g} px，本次按键未采集（调整角度/对焦）",
                    )
                elif quest_sample is None:
                    throttled_warn(
                        "manual_no_quest",
                        "当前没有有效的 Quest 位姿样本，本次按键未采集"
                        "（检查 Tracking/Send 与位姿源）",
                    )
                elif not stable:
                    throttled_warn(
                        "manual_unstable",
                        "画面尚未稳定，本次按键未采集（保持静止等待 stable: YES 再按）",
                    )

            want_capture = False
            manual_trigger = False
            if usable:
                if manual_request:
                    want_capture = True
                    manual_trigger = True
                elif auto and len(samples) < max_samples and (
                    now - last_capture_time >= min_interval_s
                ):
                    if last_C is None:
                        want_capture = True
                    else:
                        T_rel = last_C @ geo.invert_transform(pnp["T_cam_board"])
                        rot = geo.rotation_angle_deg(T_rel[:3, :3])
                        trans_mm = float(np.linalg.norm(T_rel[:3, 3]) * 1000.0)
                        if rot >= min_rotation_deg or trans_mm >= min_translation_mm:
                            want_capture = True

            if want_capture and quest_sample is not None and pnp is not None and corners is not None:
                index = len(samples)
                filename = f"{index:04d}.png"
                rel = f"images/{filename}"
                _save_png(frame, out_path / rel)
                record = {
                    "index": index,
                    "image": rel,
                    "captured_at": now_iso(),
                    "captured_host_monotonic_ns": int(ts),
                    "camera_size": [int(frame_w), int(frame_h)],
                    "manual_trigger": bool(manual_trigger),
                    "quest": {
                        "source": canonical,
                        "raw_pose_xyzw": [float(v) for v in quest_sample.pose_xyzw],
                        "T_origin_quest": geo.quest_pose7_to_matrix(
                            quest_sample.pose_xyzw
                        ).tolist(),
                        "host_monotonic_ns": int(quest_sample.host_monotonic_ns),
                        "host_unix_ns": int(quest_sample.host_unix_ns),
                        "sdk_timestamp_ns": quest_sample.sdk_timestamp_ns,
                        "sequence": int(quest_sample.sequence),
                        "skew_ms": float(skew_ms if skew_ms is not None else 0.0),
                        "tracked": True,
                    },
                    "board": {
                        "corners_px": corners.tolist(),
                        "T_cam_board": pnp["T_cam_board"].tolist(),
                        "rvec": pnp["rvec"].tolist(),
                        "tvec_m": pnp["tvec"].tolist(),
                        "reproj_rms_px": float(pnp["reproj_rms_px"]),
                        "pnp_candidates": len(cands),
                    },
                }
                samples.append(record)
                samples_doc["samples"] = samples
                write_json_atomic(out_path / "samples.json", samples_doc)
                ignore_capture_until = time.monotonic() + 0.35
                while trig.take():
                    pass
                last_C = pnp["T_cam_board"]
                last_capture_time = now
                flash_until = now + 1.0
                flash_text = f"SAVED sample #{index}"
                log(
                    f"[CAPTURE] 样本 #{index} → {rel}  "
                    f"reproj={pnp['reproj_rms_px']:.2f}px skew={skew_ms:+.1f}ms"
                )
                if len(samples) >= max_samples:
                    status = "max_samples_reached"
                    break
    except KeyboardInterrupt:
        status = "stopped_by_user"
        log("\n[INFO] 收到 Ctrl+C，保存已采集样本 ...")
    except Exception:
        status = "error"
        raise
    finally:
        trig.stop()
        if poller is not None:
            poller.close()
        if capture is not None:
            capture.release()
        preview.close()
        session["status"] = status
        session["updated_at"] = now_iso()
        session["samples"] = len(samples)
        session["elapsed_s"] = round(time.monotonic() - start, 3)
        samples_doc["samples"] = samples
        write_json_atomic(out_path / "samples.json", samples_doc)
        write_json_atomic(out_path / "session.json", session)

    log(f"[OK] 采集结束（{status}）：{len(samples)} 个样本，目录 {out_path}")
    if len(samples) < 3:
        warn(
            f"有效样本只有 {len(samples)} 个，solve 至少需要 3 个（建议 10~15 个不同姿态）"
        )
    elif len(samples) < 8:
        warn(f"有效样本 {len(samples)} 个，建议 10~15 个以覆盖更多姿态和旋转轴")
    log(
        "    下一步：python3.10 Quest2eye/quest2eye.py solve "
        f"--session \"{out_path}\""
    )
    return 0
