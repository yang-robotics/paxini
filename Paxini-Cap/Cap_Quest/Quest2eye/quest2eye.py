#!/usr/bin/env python3
"""Quest2eye — Quest 3 → PXCap III wrist camera hand-eye calibration.

Subcommands
-----------
list-cameras   enumerate V4L2 devices and identify PXCap3 wrist cameras
pose-check     print live Quest poses from every source (SDK/PC Service check)
intrinsics     calibrate camera intrinsics live or from existing images
capture        record paired checkerboard images + Quest poses
solve          eye-in-hand (AX = XB) solve from a capture session
selftest       offline synthetic tests (no hardware needed)

Run with ``python3.10`` from ``Paxini-Cap/Cap_Quest`` (see README.md in this
directory for the full workflow and coordinate conventions).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from q2e import __version__  # noqa: E402
from q2e import board as board_mod  # noqa: E402
from q2e import camera as camera_mod  # noqa: E402
from q2e import capture as capture_mod  # noqa: E402
from q2e import quest_source  # noqa: E402
from q2e import solve as solve_mod  # noqa: E402
from q2e.io_utils import (  # noqa: E402
    load_intrinsics,
    make_unique_dir,
    read_json,
    timestamp_tag,
)

DEFAULT_OUTPUT_ROOT = SCRIPT_DIR / "output"


def log(message: str) -> None:
    print(message, flush=True)


def _add_board_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--cols",
        type=int,
        default=None,
        help="棋盘格每行内角点数（默认沿用记录，否则 9）",
    )
    parser.add_argument(
        "--rows",
        type=int,
        default=None,
        help="棋盘格每列内角点数（默认沿用记录，否则 6）",
    )
    parser.add_argument(
        "--square-m",
        type=float,
        default=None,
        help="方格边长，米（默认沿用记录，否则 0.020）",
    )
    parser.add_argument(
        "--detector",
        choices=board_mod.DETECTORS,
        default=None,
        help="棋盘格检测器 classic|sb（同一数据集内不能混用；默认沿用记录，否则 classic）",
    )


def _add_preview_arg(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--preview",
        choices=("auto", "on", "off"),
        default="on",
        help="预览窗口：on=打开（默认；无显示环境自动降级为无预览），"
        "auto=有 DISPLAY 才开，off=关闭",
    )


def _build_board(
    args: argparse.Namespace,
    base: board_mod.BoardSpec | None = None,
) -> board_mod.BoardSpec:
    base = base or board_mod.BoardSpec()
    spec = board_mod.BoardSpec(
        cols=args.cols if getattr(args, "cols", None) is not None else base.cols,
        rows=args.rows if getattr(args, "rows", None) is not None else base.rows,
        square_m=(
            args.square_m
            if getattr(args, "square_m", None) is not None
            else base.square_m
        ),
        detector=(
            args.detector
            if getattr(args, "detector", None) is not None
            else base.detector
        ),
    )
    spec.validate()
    return spec


# ---------------------------------------------------------------------------
# subcommand handlers
# ---------------------------------------------------------------------------


def cmd_list_cameras(_args: argparse.Namespace) -> int:
    devices = camera_mod.discover_cameras()
    log("当前 V4L2 视频设备：")
    log(camera_mod.format_camera_table(devices))
    pxcap = [d for d in devices if d.is_pxcap and d.is_capture_node]
    if pxcap:
        log("")
        log("PXCap3 腕部相机选择器：")
        for dev in pxcap:
            hand = "左" if dev.glove_side == "left" else "右"
            exact = f"{dev.glove_side}_{dev.wrist_side}"
            log(
                f"  --camera {exact} 或 --camera /dev/{Path(dev.path).name}  →  "
                f"{hand}手套 {dev.wrist_label}"
            )
        if len(pxcap) == 1:
            log("  仅一路 PXCap3 相机，--camera auto 会直接选中它。")
        else:
            log(
                "  单只手套时可用 --camera thumb（=left，大拇指侧）或 "
                "--camera other（=right，非大拇指侧）"
            )
    else:
        log("")
        log("未发现 PXCap3 腕部相机（VID 0c45 / PID c000,cc00,000c,00cc）。")
        log("测试时仍可用 --camera /dev/videoN 显式指定其他 UVC 相机。")
    return 0


def cmd_pose_check(args: argparse.Namespace) -> int:
    return quest_source.probe_quest(duration_s=args.duration, rate_hz=args.rate)


def cmd_intrinsics(args: argparse.Namespace) -> int:
    if args.images:
        root = Path(args.images)
        base: board_mod.BoardSpec | None = None
        session_file = root / "session.json"
        if root.is_dir() and session_file.is_file():
            try:
                base = board_mod.BoardSpec.from_dict(
                    read_json(session_file).get("board")
                )
            except Exception as exc:
                log(f"[警告] 无法从 {session_file} 读取棋盘格参数：{exc}，改用默认/命令行参数")
                base = None
        spec = _build_board(args, base)
        out_file = (
            Path(args.out)
            if args.out
            else DEFAULT_OUTPUT_ROOT / "intrinsics.json"
        )
        log(f"[INFO] 离线内参标定：图像来源 {root}")
        return capture_mod.run_intrinsics_from_images(
            root, spec, out_file, reject_outliers=args.reject_outliers
        )
    if args.out:
        log("[警告] --out 仅用于离线 --images 模式；实时采集使用 --out-dir")
    if args.max_views < 3:
        raise ValueError("--max-views 至少为 3")
    spec = _build_board(args, None)
    devices = camera_mod.discover_cameras()
    device = camera_mod.resolve_camera(args.camera, devices)
    if args.out_dir:
        out_dir = Path(args.out_dir)
    else:
        out_dir = make_unique_dir(
            DEFAULT_OUTPUT_ROOT / f"intrinsics_{timestamp_tag()}"
        )
    return capture_mod.run_intrinsics_capture(
        device,
        spec,
        out_dir,
        width=args.width,
        height=args.height,
        fps=args.fps,
        pixel_format=args.pixel_format,
        preview_mode=args.preview,
        auto=args.auto,
        max_views=args.max_views,
        settle_s=args.settle_s,
        stable_px=args.stable_px,
        min_move_px=args.min_move_px,
        min_interval_s=args.min_interval_s,
        duration_s=args.duration,
        reject_outliers=args.reject_outliers,
        overwrite=args.overwrite,
        confirm=not args.no_confirm,
    )


def cmd_capture(args: argparse.Namespace) -> int:
    if args.max_samples < 1:
        raise ValueError("--max-samples 至少为 1")
    intr = load_intrinsics(args.intrinsics)
    base: board_mod.BoardSpec | None = None
    if isinstance(intr.get("board"), dict):
        try:
            base = board_mod.BoardSpec.from_dict(intr["board"])
        except Exception as exc:
            log(f"[警告] 内参文件里的 board 字段无效（{exc}），改用命令行/默认参数")
            base = None
    spec = _build_board(args, base)
    if base is not None and base.to_dict() != spec.to_dict():
        log(
            "[警告] 本次使用的棋盘格参数 "
            f"{spec.to_dict()} 与内参标定时记录的 {base.to_dict()} 不一致；"
            "请确认是同一块板（方格边长影响平移量纲）。"
        )
    devices = camera_mod.discover_cameras()
    device = None
    recorded = intr.get("camera")
    recorded_path = recorded.get("path") if isinstance(recorded, dict) else None
    if args.camera == "auto" and recorded_path:
        match = next(
            (
                d
                for d in devices
                if d.path == recorded_path and d.is_capture_node
            ),
            None,
        )
        if match is not None:
            device = match
            log(f"[INFO] 沿用内参标定时的相机：{device.short_text()}")
    if device is None:
        device = camera_mod.resolve_camera(args.camera, devices)
    if args.out_dir:
        out_dir = Path(args.out_dir)
    else:
        out_dir = make_unique_dir(DEFAULT_OUTPUT_ROOT / f"capture_{timestamp_tag()}")
    return capture_mod.run_hand_eye_capture(
        device,
        spec,
        intr,
        out_dir,
        pose_source=args.pose_source,
        pose_side=args.pose_side,
        quest_rate_hz=args.quest_rate,
        quest_timeout_s=args.quest_timeout,
        max_pose_age_ms=args.max_pose_age_ms,
        fps=args.fps,
        pixel_format=args.pixel_format,
        preview_mode=args.preview,
        auto=args.auto,
        max_samples=args.max_samples,
        settle_s=args.settle_s,
        stable_px=args.stable_px,
        min_rotation_deg=args.min_rotation_deg,
        min_translation_mm=args.min_translation_mm,
        min_interval_s=args.min_interval_s,
        max_reproj_px=args.max_reproj_px,
        duration_s=args.duration,
        overwrite=args.overwrite,
    )


def cmd_solve(args: argparse.Namespace) -> int:
    session_dir = Path(args.session)
    out_path = Path(args.out) if args.out else session_dir / "result.json"
    result = solve_mod.solve_session(
        session_dir,
        out_path=out_path,
        intrinsics_override=args.intrinsics,
        max_reproj_px=args.max_reproj_px,
        reject_outliers=args.reject_outliers,
        max_residual_deg=args.max_residual_deg,
        max_residual_mm=args.max_residual_mm,
        translation_scale_m=args.translation_scale_m,
        jackknife=not args.no_jackknife,
    )
    log(solve_mod.format_result_summary(result))
    log(f"结果已写入：{out_path.resolve()}")
    return 0


def cmd_verify(args: argparse.Namespace) -> int:
    from q2e import verify as verify_mod

    html_path = args.html
    if html_path == "AUTO":
        html_path = Path(args.session) / "verify.html"
    return verify_mod.run_verify(
        args.session,
        args.result,
        save_path=args.save,
        no_show=args.no_show,
        frame_sample=args.frame_sample,
        all_frames=args.all_frames,
        max_reproj_px=args.max_reproj_px,
        html_path=html_path,
    )


def cmd_selftest(_args: argparse.Namespace) -> int:
    import selftest as selftest_mod

    return selftest_mod.run_selftest()


# ---------------------------------------------------------------------------
# parser
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="quest2eye.py",
        description=(
            "Quest 3 → PXCap III 腕部相机坐标系转换（眼在手上手眼标定）。\n"
            "流程：list-cameras 确认相机 → intrinsics 标内参 → capture 采样本 "
            "→ solve 解 T_quest_to_cam → verify 三维图肉眼验证。\n"
            "所有命令用 python3.10 在 Paxini-Cap/Cap_Quest 下执行，"
            "例如：python3.10 Quest2eye/quest2eye.py solve --session output/capture_xxx"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--version", action="version", version=f"quest2eye {__version__}"
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_list = sub.add_parser(
        "list-cameras", help="列出 V4L2 视频设备并识别 PXCap3 左右腕部相机"
    )
    p_list.set_defaults(func=cmd_list_cameras)

    p_pose = sub.add_parser(
        "pose-check", help="打印各 Quest 位姿源的实时读数（检查 PC Service/SDK）"
    )
    p_pose.add_argument("--duration", type=float, default=3.0, help="运行秒数，默认 3")
    p_pose.add_argument("--rate", type=float, default=2.0, help="打印频率 Hz，默认 2")
    p_pose.set_defaults(func=cmd_pose_check)

    p_intr = sub.add_parser(
        "intrinsics",
        help="标定相机内参：实时采集棋盘格（默认）或 --images 离线标定",
    )
    p_intr.add_argument(
        "--camera",
        default="auto",
        help="相机选择：auto|thumb|left|other|right|left_thumb|right_thumb|/dev/videoN",
    )
    p_intr.add_argument(
        "--images",
        help="离线模式：已有图像目录，或 hand-eye capture session 目录（自动读 board 参数）",
    )
    p_intr.add_argument("--out-dir", help="实时模式输出目录（默认 output/intrinsics_<时间>）")
    p_intr.add_argument("--out", help="离线模式输出 JSON（默认 output/intrinsics.json）")
    p_intr.add_argument("--width", type=int, default=1280, help="采集宽度，默认 1280")
    p_intr.add_argument("--height", type=int, default=720, help="采集高度，默认 720")
    p_intr.add_argument("--fps", type=int, default=30, help="采集帧率，默认 30")
    p_intr.add_argument(
        "--pixel-format",
        choices=("MJPG", "YUYV", "AUTO"),
        default="MJPG",
        help="V4L2 像素格式，默认 MJPG",
    )
    p_intr.add_argument(
        "--auto",
        action="store_true",
        help="自动采集：棋盘格稳定且与上一张视图差异足够大时自动拍摄",
    )
    p_intr.add_argument("--max-views", type=int, default=20, help="最多采集视图数，默认 20")
    p_intr.add_argument("--settle-s", type=float, default=0.3, help="稳定判定时长，默认 0.3 s")
    p_intr.add_argument(
        "--stable-px",
        type=float,
        default=1.5,
        help="稳定判定角点帧间中位位移阈值 px，默认 1.5；一直显示 stable: no 可适当调大",
    )
    p_intr.add_argument(
        "--min-move-px",
        type=float,
        default=25.0,
        help="自动模式：与上一张视图的角点平均位移阈值 px，默认 25",
    )
    p_intr.add_argument("--min-interval-s", type=float, default=0.4, help="自动模式最小间隔，默认 0.4 s")
    p_intr.add_argument("--duration", type=float, default=0.0, help="最长运行秒数，0=不限")
    p_intr.add_argument(
        "--reject-outliers",
        action="store_true",
        help="内参标定后剔除重投影误差明显偏大的视图并重标",
    )
    p_intr.add_argument("--overwrite", action="store_true", help="允许覆盖非空输出目录")
    p_intr.add_argument(
        "--no-confirm",
        action="store_true",
        help="手动模式下按拍摄键直接保存，不再进入“Enter/y 确认 / n 放弃”确认步骤（默认需要确认）",
    )
    _add_preview_arg(p_intr)
    _add_board_args(p_intr)
    p_intr.set_defaults(func=cmd_intrinsics)

    p_cap = sub.add_parser(
        "capture",
        help="采集手眼标定样本（棋盘格图像 + Quest 位姿），需要先完成 intrinsics",
    )
    p_cap.add_argument("--intrinsics", required=True, help="intrinsics 子命令产出的 intrinsics.json")
    p_cap.add_argument(
        "--camera",
        default="auto",
        help="相机选择（默认 auto：优先沿用内参标定时的相机）",
    )
    p_cap.add_argument("--out-dir", help="输出目录（默认 output/capture_<时间>）")
    p_cap.add_argument(
        "--pose-source",
        choices=("controller", "hand", "head"),
        default="controller",
        help="Quest 位姿源：controller（默认）|hand|head；必须与相机刚性固定",
    )
    p_cap.add_argument(
        "--pose-side",
        choices=("auto", "left", "right"),
        default="auto",
        help="手柄/手部侧；auto 跟随相机所属手套，head 位姿源忽略此项",
    )
    p_cap.add_argument("--quest-rate", type=float, default=120.0, help="Quest 轮询 Hz，默认 120")
    p_cap.add_argument(
        "--quest-timeout",
        type=float,
        default=30.0,
        help="等待有效 Quest 位姿的最长秒数，默认 30；0=不限时（等待期间预览窗口会先打开）",
    )
    p_cap.add_argument(
        "--max-pose-age-ms",
        type=float,
        default=100.0,
        help="Quest 样本与相机帧最大允许时间差 ms，默认 100",
    )
    p_cap.add_argument("--fps", type=int, default=30, help="相机帧率，默认 30")
    p_cap.add_argument(
        "--pixel-format",
        choices=("MJPG", "YUYV", "AUTO"),
        default="MJPG",
        help="V4L2 像素格式，默认 MJPG",
    )
    p_cap.add_argument(
        "--auto",
        action="store_true",
        help="自动采集：稳定且相机相对棋盘格旋转/平移变化足够大时自动拍摄",
    )
    p_cap.add_argument("--max-samples", type=int, default=20, help="最多样本数，默认 20")
    p_cap.add_argument("--settle-s", type=float, default=0.3, help="稳定判定时长，默认 0.3 s")
    p_cap.add_argument(
        "--stable-px",
        type=float,
        default=1.5,
        help="稳定判定角点帧间中位位移阈值 px，默认 1.5；一直显示 stable: no 可适当调大",
    )
    p_cap.add_argument(
        "--min-rotation-deg",
        type=float,
        default=5.0,
        help="自动模式：与上一样本的相对旋转阈值 °，默认 5",
    )
    p_cap.add_argument(
        "--min-translation-mm",
        type=float,
        default=20.0,
        help="自动模式：与上一样本的相对平移阈值 mm，默认 20",
    )
    p_cap.add_argument("--min-interval-s", type=float, default=0.2, help="自动模式最小间隔，默认 0.2 s")
    p_cap.add_argument(
        "--max-reproj-px",
        type=float,
        default=2.0,
        help="单帧 PnP 重投影 RMS 上限 px，超过不采集，默认 2.0",
    )
    p_cap.add_argument("--duration", type=float, default=0.0, help="最长运行秒数，0=不限")
    p_cap.add_argument("--overwrite", action="store_true", help="允许覆盖非空输出目录")
    _add_preview_arg(p_cap)
    _add_board_args(p_cap)
    p_cap.set_defaults(func=cmd_capture)

    p_solve = sub.add_parser(
        "solve", help="从 capture 会话离线求解 T_quest_to_cam 并输出质量报告"
    )
    p_solve.add_argument("--session", required=True, help="capture 输出目录（含 session.json/samples.json）")
    p_solve.add_argument(
        "--out",
        help="结果 JSON 路径（默认 <session>/result.json）",
    )
    p_solve.add_argument(
        "--intrinsics",
        help="覆盖 session 内的内参快照（分辨率必须与采集一致）",
    )
    p_solve.add_argument(
        "--max-reproj-px",
        type=float,
        default=2.0,
        help="样本 PnP 重投影 RMS 上限 px，超过跳过，默认 2.0",
    )
    p_solve.add_argument(
        "--reject-outliers",
        action="store_true",
        help="按 --max-residual-deg/--max-residual-mm 迭代剔除离群样本",
    )
    p_solve.add_argument("--max-residual-deg", type=float, default=2.0, help="离群判据：旋转残差 °，默认 2.0")
    p_solve.add_argument("--max-residual-mm", type=float, default=10.0, help="离群判据：平移残差 mm，默认 10.0")
    p_solve.add_argument(
        "--translation-scale-m",
        type=float,
        default=0.1,
        help="优化中旋转(rad)与平移(m)的权重尺度，默认 0.1 m",
    )
    p_solve.add_argument(
        "--no-jackknife",
        action="store_true",
        help="跳过留一法稳定性检查（更快）",
    )
    p_solve.set_defaults(func=cmd_solve)

    p_verify = sub.add_parser(
        "verify",
        help="把 Quest 位姿坐标系、相机坐标系与棋盘格画到同一张三维图，肉眼验证结果矩阵",
    )
    p_verify.add_argument(
        "--session", required=True, help="capture 会话目录（含 session.json/samples.json）"
    )
    p_verify.add_argument(
        "--result",
        help="结果 JSON（默认 <session>/result.json）；也可指定旧会话的结果来验证新采集的会话",
    )
    p_verify.add_argument(
        "--save",
        help="保存 PNG 路径；无图形界面时默认保存到 <session>/verify.png",
    )
    p_verify.add_argument(
        "--html",
        nargs="?",
        const="AUTO",
        default=None,
        metavar="PATH",
        help="同时生成可交互的独立 HTML 三维可视化；不写 PATH 时默认存到 <session>/verify.html",
    )
    p_verify.add_argument(
        "--no-show", action="store_true", help="只保存不弹窗（或由无界面环境自动决定）"
    )
    p_verify.add_argument(
        "--frame-sample",
        type=int,
        default=None,
        help="画坐标轴/视锥的样本 index（默认第一个参与样本）",
    )
    p_verify.add_argument(
        "--all-frames",
        action="store_true",
        help="给所有样本都画 Quest 位姿坐标系与相机坐标系（样本多时较密）",
    )
    p_verify.add_argument(
        "--max-reproj-px",
        type=float,
        default=2.0,
        help="样本 PnP 重投影 RMS 上限 px，超过跳过，默认 2.0",
    )
    p_verify.set_defaults(func=cmd_verify)

    p_test = sub.add_parser("selftest", help="离线自检（合成数据，不连硬件）")
    p_test.set_defaults(func=cmd_selftest)

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except KeyboardInterrupt:
        print("\n[INFO] 已中断。", file=sys.stderr, flush=True)
        return 130
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"[错误] {exc}", file=sys.stderr, flush=True)
        return 2


if __name__ == "__main__":
    sys.exit(main())
