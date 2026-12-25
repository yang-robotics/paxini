"""PXCap III wrist camera discovery and OpenCV V4L2 capture.

The USB identity table matches ``Paxini-Dex/py_demo/Cap_demo/camera_preview.py``
(PXCap Studio's ``CAMERA_PRODUCT_IDS_BY_HANDEDNESS``):

=========  ==========  ==============  ==================
glove      USB VID     thumb-side PID  non-thumb-side PID
=========  ==========  ==============  ==================
left       0c45        c000            cc00
right      0c45        000c            00cc
=========  ==========  ==============  ==================
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

PXCAP_VENDOR_ID = "0c45"
# product_id -> (glove_side, wrist_side)
PXCAP_PRODUCTS = {
    "c000": ("left", "thumb"),
    "cc00": ("left", "other"),
    "000c": ("right", "thumb"),
    "00cc": ("right", "other"),
}
WRIST_LABELS = {
    "thumb": "大拇指侧腕部相机",
    "other": "非大拇指侧腕部相机",
}
WRIST_LABELS_EN = {"thumb": "thumb_side", "other": "non_thumb_side"}
SELECTOR_ALIASES = {
    # In the dual-camera preview window the thumb-side feed is on the left.
    "thumb": "thumb",
    "left": "thumb",
    "大拇指": "thumb",
    "大拇指侧": "thumb",
    "other": "other",
    "right": "other",
    "non_thumb": "other",
    "nonthumb": "other",
    "非大拇指": "other",
    "非大拇指侧": "other",
}


@dataclass(frozen=True)
class CameraDevice:
    path: str
    name: str
    vendor_id: str
    product_id: str
    index: int
    usb_path: str
    usb_serial: str | None = None

    @property
    def is_pxcap(self) -> bool:
        return (
            self.vendor_id.lower() == PXCAP_VENDOR_ID
            and self.product_id.lower() in PXCAP_PRODUCTS
        )

    @property
    def glove_side(self) -> str | None:
        pair = PXCAP_PRODUCTS.get(self.product_id.lower())
        return pair[0] if pair else None

    @property
    def wrist_side(self) -> str | None:
        pair = PXCAP_PRODUCTS.get(self.product_id.lower())
        return pair[1] if pair else None

    @property
    def wrist_label(self) -> str | None:
        side = self.wrist_side
        return WRIST_LABELS.get(side) if side else None

    @property
    def is_capture_node(self) -> bool:
        return self.index == 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "path": self.path,
            "name": self.name,
            "vendor_id": self.vendor_id,
            "product_id": self.product_id,
            "index": self.index,
            "usb_path": self.usb_path,
            "usb_serial": self.usb_serial,
            "is_pxcap": self.is_pxcap,
            "glove_side": self.glove_side,
            "wrist_side": self.wrist_side,
            "wrist_label": self.wrist_label,
        }

    def short_text(self) -> str:
        if self.is_pxcap:
            hand = "左手套" if self.glove_side == "left" else "右手套"
            return f"{self.path} ({hand} {self.wrist_label}, {self.vendor_id}:{self.product_id})"
        return (
            f"{self.path} ({self.vendor_id}:{self.product_id}, "
            f"index={self.index}, {self.name})"
        )


def _read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace").strip()


def discover_cameras(
    sysfs_root: Path = Path("/sys/class/video4linux"),
    dev_root: Path = Path("/dev"),
) -> list[CameraDevice]:
    """Enumerate V4L2 video nodes with their USB identity (read-only)."""
    if not sysfs_root.is_dir():
        return []
    devices: list[CameraDevice] = []
    entries = sorted(
        sysfs_root.glob("video*"),
        key=lambda p: int(p.name[5:]) if p.name[5:].isdigit() else 10**9,
    )
    for node in entries:
        try:
            device_path = (node / "device").resolve()
            usb = next(
                (
                    parent
                    for parent in (device_path, *device_path.parents)
                    if (parent / "idVendor").is_file()
                ),
                None,
            )
            if usb is None:
                continue
            serial_path = usb / "serial"
            serial = _read_text(serial_path) if serial_path.is_file() else None
            devices.append(
                CameraDevice(
                    path=str(dev_root / node.name),
                    name=_read_text(node / "name"),
                    vendor_id=_read_text(usb / "idVendor").lower(),
                    product_id=_read_text(usb / "idProduct").lower(),
                    index=int(_read_text(node / "index")),
                    usb_path=str(usb),
                    usb_serial=serial,
                )
            )
        except (OSError, ValueError):
            continue
    return devices


def format_camera_table(devices: Sequence[CameraDevice]) -> str:
    if not devices:
        return "未发现 USB 视频设备"
    lines = []
    for dev in devices:
        node_flag = "采集节点" if dev.is_capture_node else f"index={dev.index}"
        if dev.is_pxcap:
            hand = "左手套" if dev.glove_side == "left" else "右手套"
            kind = f"PXCap3 {hand} · {dev.wrist_label}"
        else:
            kind = "其他 UVC 设备"
        lines.append(
            f"  {dev.path:<14} {dev.vendor_id}:{dev.product_id:<6} "
            f"{node_flag:<9} {kind:<24} {dev.name}"
        )
    return "\n".join(lines)


def _selector_options(devices: Sequence[CameraDevice]) -> str:
    pxcap = [d for d in devices if d.is_pxcap and d.is_capture_node]
    return format_camera_table(pxcap or devices)


def resolve_camera(
    selector: str | None,
    devices: Sequence[CameraDevice],
) -> CameraDevice:
    """Resolve a camera selector to one PXCap capture node.

    Selectors: ``auto``; an explicit ``/dev/videoN`` (or ``videoN``);
    ``thumb``/``left`` (thumb-side wrist camera, left feed in the dual
    preview); ``other``/``right``/``non_thumb`` (non-thumb side); and the
    unambiguous ``left_thumb``, ``left_other``, ``right_thumb``,
    ``right_other`` when both gloves are attached.
    """
    selector = (selector or "auto").strip()
    lowered = selector.lower()
    capture_devices = [d for d in devices if d.is_capture_node]
    if lowered == "auto":
        pxcap = [d for d in capture_devices if d.is_pxcap]
        if len(pxcap) == 1:
            return pxcap[0]
        if not pxcap:
            raise RuntimeError(
                "未发现 PXCap3 腕部相机（USB VID 0c45 / PID c000,cc00,000c,00cc）。\n"
                "  当前视频设备：\n"
                f"{format_camera_table(devices)}\n"
                "  确认相机已连接；若坚持使用其他 UVC 设备，请显式传 --camera /dev/videoN。"
            )
        raise RuntimeError(
            "发现多路 PXCap3 腕部相机，无法自动选择：\n"
            f"{format_camera_table(pxcap)}\n"
            "  请用 --camera thumb|other（单只手套）或 left_thumb|left_other|"
            "right_thumb|right_other，或直接传 --camera /dev/videoN。"
        )

    if lowered.startswith("/dev/") or lowered.startswith("video"):
        wanted = lowered if lowered.startswith("/dev/") else f"/dev/{lowered}"
        for dev in devices:
            if dev.path == wanted:
                if not dev.is_capture_node:
                    raise RuntimeError(
                        f"{wanted} 不是 index=0 的图像采集节点（index={dev.index}）。"
                    )
                return dev
        raise RuntimeError(
            f"未找到视频节点 {wanted}。当前视频设备：\n{format_camera_table(devices)}"
        )

    exact = {
        "left_thumb": ("left", "thumb"),
        "left_other": ("left", "other"),
        "right_thumb": ("right", "thumb"),
        "right_other": ("right", "other"),
    }
    if lowered in exact:
        glove, wrist = exact[lowered]
        matches = [
            d
            for d in capture_devices
            if d.is_pxcap and d.glove_side == glove and d.wrist_side == wrist
        ]
        if len(matches) == 1:
            return matches[0]
        if not matches:
            raise RuntimeError(
                f"未找到 {lowered} 对应的 PXCap3 相机。当前视频设备：\n"
                f"{format_camera_table(devices)}"
            )
        raise RuntimeError(
            f"发现多个 {lowered} 相机，请用 --camera /dev/videoN 指定：\n"
            f"{format_camera_table(matches)}"
        )

    if lowered in SELECTOR_ALIASES:
        wrist = SELECTOR_ALIASES[lowered]
        matches = [
            d
            for d in capture_devices
            if d.is_pxcap and d.wrist_side == wrist
        ]
        if len(matches) == 1:
            return matches[0]
        if not matches:
            raise RuntimeError(
                f"未找到腕部相机 {selector!r}（{WRIST_LABELS[wrist]}）。当前视频设备：\n"
                f"{format_camera_table(devices)}"
            )
        raise RuntimeError(
            f"--camera {selector} 匹配到多路腕部相机（左右手套都插着？）：\n"
            f"{format_camera_table(matches)}\n"
            "  请改用 left_thumb|left_other|right_thumb|right_other 或 --camera /dev/videoN。"
        )

    raise RuntimeError(
        f"无法识别的 --camera {selector!r}。可用：auto、/dev/videoN、thumb|left、"
        f"other|right、left_thumb、left_other、right_thumb、right_other。\n"
        f"当前视频设备：\n{format_camera_table(devices)}"
    )


def fourcc_to_str(value: float) -> str:
    code = int(value)
    chars = [chr((code >> (8 * i)) & 0xFF) for i in range(4)]
    return "".join(c if c.isprintable() else "?" for c in chars)


def open_camera(
    device_path: str,
    width: int,
    height: int,
    fps: int,
    pixel_format: str = "MJPG",
    first_frame_timeout_s: float = 5.0,
) -> tuple[Any, dict[str, Any]]:
    """Open a V4L2 camera with OpenCV and read the first frame.

    Returns ``(capture, info)``.  Caller owns ``capture`` and must release it.
    """
    import cv2

    if not Path(device_path).exists():
        raise RuntimeError(f"视频节点不存在：{device_path}")
    capture = cv2.VideoCapture(device_path, cv2.CAP_V4L2)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(
            f"无法打开相机 {device_path}。请检查：设备未被 PXCap Studio / 其他预览程序占用、"
            "当前用户在 video 组、USB 连接正常。"
        )
    try:
        if pixel_format and pixel_format.upper() != "AUTO":
            capture.set(
                cv2.CAP_PROP_FOURCC,
                cv2.VideoWriter_fourcc(*pixel_format.upper()[:4]),
            )
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
        capture.set(cv2.CAP_PROP_FPS, float(fps))
        try:
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        deadline = time.monotonic() + first_frame_timeout_s
        frame = None
        while time.monotonic() < deadline:
            ok, candidate = capture.read()
            if ok and candidate is not None and candidate.size > 0:
                frame = candidate
                break
            time.sleep(0.02)
        if frame is None:
            raise RuntimeError(
                f"相机 {device_path} 已打开但 {first_frame_timeout_s:g} 秒内没有画面。"
                "确认分辨率/帧率被设备支持，或降低 --width/--height/--fps 后重试。"
            )
        info = {
            "device": device_path,
            "requested": {
                "width": int(width),
                "height": int(height),
                "fps": int(fps),
                "pixel_format": pixel_format.upper(),
            },
            "width": int(capture.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps": float(capture.get(cv2.CAP_PROP_FPS)),
            "fourcc": fourcc_to_str(capture.get(cv2.CAP_PROP_FOURCC)),
            "actual_frame_shape": [
                int(frame.shape[1]),
                int(frame.shape[0]),
            ],
        }
        return capture, info
    except Exception:
        capture.release()
        raise


def read_frame_timed(capture: Any) -> tuple[bool, Any, int]:
    """Read one frame and return ``(ok, frame, host_monotonic_ns_midpoint)``."""
    start_ns = time.monotonic_ns()
    ok, frame = capture.read()
    end_ns = time.monotonic_ns()
    return ok, frame, (start_ns + end_ns) // 2


def preview_enabled(mode: str) -> bool:
    """Resolve ``--preview auto|on|off`` against the current display environment."""
    if mode == "off":
        return False
    if mode == "on":
        return True
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
