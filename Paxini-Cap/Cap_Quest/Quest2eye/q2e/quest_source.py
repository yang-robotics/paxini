"""Quest 3 pose source via the XRoboToolKit Python SDK.

Mirrors ``Cap_Quest/capture/quest3.py``'s ``XrtReader``: raw poses are seven
numbers ``x, y, z, qx, qy, qz, qw`` (metres, quaternion xyzw) in the
XRoboToolKit tracking frame.  Samples keep the raw SDK values so the session
file is self-describing; the calibration pipeline converts them with
``geometry.quest_pose7_to_matrix`` (raw numbers used directly as a
right-handed pose, no axis flip -- see that module's docstring).
"""

from __future__ import annotations

import math
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any

from .geometry import is_valid_pose7

POSE_SOURCES = ("head", "controller", "hand")
POSE_SIDES = ("left", "right")


class QuestSourceError(RuntimeError):
    """Raised when the Quest SDK / PC Service cannot deliver a pose."""


def is_tracked_pose7(values: Any) -> bool:
    """Finite pose with plausible quaternion, excluding the SDK's zero placeholder.

    XRoboToolKit reports an asleep/disconnected controller (and sometimes an
    inactive hand) as position (0,0,0) with identity quaternion.  A real tracked
    body is never exactly at the tracking-origin with identity orientation, so
    treating that exact pattern as untracked avoids capturing frozen zero poses.
    """
    if not is_valid_pose7(values):
        return False
    x, y, z, qx, qy, qz, qw = (float(v) for v in values[:7])
    placeholder = (
        abs(x) < 1e-9
        and abs(y) < 1e-9
        and abs(z) < 1e-9
        and abs(qx) < 1e-9
        and abs(qy) < 1e-9
        and abs(qz) < 1e-9
        and abs(abs(qw) - 1.0) < 1e-9
    )
    return not placeholder


def log(message: str) -> None:
    print(message, flush=True)


def warn(message: str) -> None:
    print(f"[警告] {message}", file=sys.stderr, flush=True)


def normalize_pose_source(source: str, side: str | None = None) -> tuple[str, str | None, str]:
    """Return ``(base, side, canonical)``, e.g. ``('controller', 'left', 'controller.left')``."""
    text = (source or "").strip().lower().replace("-", "_").replace(".", "_")
    if text in ("head", "headset"):
        return "head", None, "head"
    for base in ("controller", "hand"):
        if text == base:
            if side not in POSE_SIDES:
                raise QuestSourceError(
                    f"--pose-source {base} 需要 --pose-side left|right（当前 {side!r}）"
                )
            return base, side, f"{base}.{side}"
        if text in (f"{base}_left", f"{base}_right"):
            parsed = text.rsplit("_", 1)[1]
            if side not in (None, "auto") and side != parsed:
                raise QuestSourceError(
                    f"--pose-source {source} 与 --pose-side {side} 矛盾"
                )
            return base, parsed, f"{base}.{parsed}"
    raise QuestSourceError(
        f"未知位姿源 {source!r}。可选 head、controller、hand（后两者需要 --pose-side）。"
    )


def import_sdk() -> Any:
    try:
        import xrobotoolkit_sdk as xrt  # type: ignore
    except Exception as exc:  # pragma: no cover - depends on the host install
        raise QuestSourceError(
            "未安装 xrobotoolkit_sdk。请先按 Paxini-Cap 的说明安装："
            "pip install --upgrade xrobotoolkit-sdk"
        ) from exc
    return xrt


def _to_builtin(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if hasattr(value, "tolist"):
        return _to_builtin(value.tolist())
    if isinstance(value, (list, tuple)):
        return [_to_builtin(item) for item in value]
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


@dataclass(frozen=True)
class QuestSample:
    sequence: int
    host_monotonic_ns: int
    host_unix_ns: int
    sdk_timestamp_ns: int | None
    pose_xyzw: tuple[float, float, float, float, float, float, float] | None
    tracked: bool
    available: bool

    def to_dict(self) -> dict[str, Any]:
        return {
            "sequence": self.sequence,
            "host_monotonic_ns": self.host_monotonic_ns,
            "host_unix_ns": self.host_unix_ns,
            "sdk_timestamp_ns": self.sdk_timestamp_ns,
            "raw_pose_xyzw": list(self.pose_xyzw) if self.pose_xyzw else None,
            "tracked": self.tracked,
            "available": self.available,
        }


class QuestPoller:
    """Background poller keeping the most recent raw Quest pose samples."""

    def __init__(
        self,
        xrt: Any,
        source: str,
        side: str | None,
        rate_hz: float = 120.0,
        max_samples: int = 600,
    ) -> None:
        self.xrt = xrt
        self.source, self.side, self.canonical = normalize_pose_source(source, side)
        self.rate_hz = max(1.0, float(rate_hz))
        self._samples: deque[QuestSample] = deque(maxlen=max_samples)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sequence = 0
        self.errors: dict[str, str] = {}
        self.samples_total = 0
        self.valid_samples = 0
        self._closed = False

    # -- SDK calls ---------------------------------------------------------
    def _call(self, method_name: str, default: Any = None) -> Any:
        method = getattr(self.xrt, method_name, None)
        if not callable(method):
            return default
        try:
            return method()
        except Exception as exc:
            if method_name not in self.errors:
                self.errors[method_name] = str(exc)
                warn(f"读取 {method_name} 失败：{exc}")
            return default

    def _read_pose(self) -> tuple[Any, bool]:
        if self.source == "head":
            return self._call("get_headset_pose"), callable(
                getattr(self.xrt, "get_headset_pose", None)
            )
        if self.source == "controller":
            method = f"get_{self.side}_controller_pose"
            return self._call(method), callable(getattr(self.xrt, method, None))
        # hand tracking: repository convention is joint[0] (the wrist).
        active = bool(self._call(f"get_{self.side}_hand_is_active", False))
        if not active:
            return None, callable(
                getattr(self.xrt, f"get_{self.side}_hand_is_active", None)
            )
        joints = self._call(f"get_{self.side}_hand_tracking_state")
        if isinstance(joints, (list, tuple)) and joints:
            return joints[0], True
        return None, True

    def poll_once(self) -> QuestSample:
        mono_start = time.monotonic_ns()
        unix_start = time.time_ns()
        raw_pose, available = self._read_pose()
        sdk_ts = self._call("get_time_stamp_ns")
        mono_end = time.monotonic_ns()
        unix_end = time.time_ns()
        self._sequence += 1
        values = _to_builtin(raw_pose)
        pose: tuple[float, ...] | None = None
        tracked = False
        if is_tracked_pose7(values):
            numeric = tuple(float(v) for v in values[:7])
            pose = numeric  # type: ignore[assignment]
            tracked = True
        try:
            sdk_ts = int(sdk_ts) if sdk_ts is not None else None
        except (TypeError, ValueError):
            sdk_ts = None
        sample = QuestSample(
            sequence=self._sequence,
            host_monotonic_ns=(mono_start + mono_end) // 2,
            host_unix_ns=(unix_start + unix_end) // 2,
            sdk_timestamp_ns=sdk_ts,
            pose_xyzw=pose,
            tracked=tracked,
            available=bool(available),
        )
        with self._lock:
            self._samples.append(sample)
            self.samples_total += 1
            if tracked:
                self.valid_samples += 1
        return sample

    def _run(self) -> None:
        period = 1.0 / self.rate_hz
        while not self._stop.is_set():
            now = time.monotonic()
            try:
                self.poll_once()
            except Exception as exc:  # pragma: no cover - defensive
                if "poll" not in self.errors:
                    self.errors["poll"] = str(exc)
                warn(f"Quest 轮询异常：{exc}")
            next_time = now + period
            while not self._stop.is_set() and time.monotonic() < next_time:
                time.sleep(min(0.02, max(0.0, next_time - time.monotonic())))

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="quest-poller", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.stop()
        close = getattr(self.xrt, "close", None)
        if callable(close):
            try:
                close()
            except Exception as exc:
                warn(f"关闭 XRoboToolkit SDK 时出现异常：{exc}")

    def wait_for_valid(self, timeout_s: float = 10.0) -> bool:
        deadline = time.monotonic() + max(0.0, timeout_s)
        while time.monotonic() < deadline:
            with self._lock:
                if any(s.tracked for s in self._samples):
                    return True
            time.sleep(0.02)
        return False

    def nearest(
        self,
        target_monotonic_ns: int,
        max_age_s: float = 0.1,
    ) -> tuple[QuestSample, float] | None:
        """Nearest tracked sample to ``target_monotonic_ns`` within ``max_age_s``."""
        max_age_ns = int(max_age_s * 1e9)
        best: QuestSample | None = None
        best_diff: int | None = None
        with self._lock:
            for sample in self._samples:
                if not sample.tracked or sample.pose_xyzw is None:
                    continue
                diff = abs(sample.host_monotonic_ns - target_monotonic_ns)
                if best_diff is None or diff < best_diff:
                    best, best_diff = sample, diff
        if best is None or best_diff is None or best_diff > max_age_ns:
            return None
        skew_ms = (best.host_monotonic_ns - target_monotonic_ns) / 1e6
        return best, skew_ms


def open_quest_poller(
    source: str,
    side: str | None,
    rate_hz: float = 120.0,
    ready_timeout_s: float = 10.0,
    wait_ready: bool = True,
) -> QuestPoller:
    """Initialise xrobotoolkit_sdk and start polling.

    With ``wait_ready=True`` (default) this blocks until a valid pose arrives or
    ``ready_timeout_s`` elapses.  ``wait_ready=False`` returns immediately so a
    caller can keep drawing a camera preview while waiting for the headset to
    wake up / be worn.
    """
    base, resolved_side, canonical = normalize_pose_source(source, side)
    xrt = import_sdk()
    needed: list[str] = []
    if base == "head":
        needed = ["get_headset_pose"]
    elif base == "controller":
        needed = [f"get_{resolved_side}_controller_pose"]
    else:
        needed = [
            f"get_{resolved_side}_hand_is_active",
            f"get_{resolved_side}_hand_tracking_state",
        ]
    missing = [name for name in needed if not callable(getattr(xrt, name, None))]
    if missing:
        raise QuestSourceError(
            "当前 xrobotoolkit_sdk 缺少必要接口：" + ", ".join(missing)
        )
    try:
        init_result = xrt.init()
    except Exception as exc:
        raise QuestSourceError(
            f"xrobotoolkit_sdk.init() 失败：{exc}。请确认 XRoboToolkit PC Service 已启动，"
            "Quest 已打开 XRoboToolKit APK 并开启 Tracking 和 Send。"
        ) from exc
    if init_result is False:
        raise QuestSourceError(
            "xrobotoolkit_sdk.init() 返回失败。请确认 PC Service 正在运行，"
            "Quest 与电脑在同一局域网且 APK 的 Tracking/Send 已打开。"
        )
    poller = QuestPoller(xrt, source, side, rate_hz=rate_hz)
    poller.start()
    log(f"[INFO] Quest 位姿源已连接：{canonical}（轮询 {rate_hz:g} Hz）")
    if not wait_ready:
        return poller
    if not poller.wait_for_valid(ready_timeout_s):
        samples = poller.samples_total
        valid = poller.valid_samples
        poller.close()
        detail = f"（{ready_timeout_s:g} 秒内收到 {samples} 条样本，其中有效 {valid} 条）"
        raise QuestSourceError(
            f"Quest 位姿源 {canonical} 在 {ready_timeout_s:g} 秒内没有有效位姿{detail}。"
            "请检查头显/手柄是否被追踪、APK 是否在前台、Tracking/Send 是否开启；"
            "可先用 pose-check 子命令看各来源读数。"
        )
    return poller


def probe_quest(duration_s: float = 3.0, rate_hz: float = 2.0) -> int:
    """Print all Quest pose sources for a few seconds (diagnostic helper)."""
    xrt = import_sdk()

    def safe_call(name: str, default: Any = None) -> Any:
        fn = getattr(xrt, name, None)
        if not callable(fn):
            return default
        try:
            return fn()
        except Exception:
            return default

    try:
        result = xrt.init()
    except Exception as exc:
        raise QuestSourceError(
            f"xrobotoolkit_sdk.init() 失败：{exc}。请确认 XRoboToolKit PC Service 已启动。"
        ) from exc
    if result is False:
        raise QuestSourceError("xrobotoolkit_sdk.init() 返回失败。")
    start = time.monotonic()
    period = 1.0 / max(0.1, rate_hz)
    n = 0
    try:
        while time.monotonic() - start < duration_s:
            n += 1
            stamp = time.monotonic() - start
            rows = []
            head = _to_builtin(safe_call("get_headset_pose"))
            rows.append(("head", head))
            for side in ("left", "right"):
                pose = _to_builtin(safe_call(f"get_{side}_controller_pose"))
                rows.append((f"controller.{side}", pose))
            for side in ("left", "right"):
                active = bool(safe_call(f"get_{side}_hand_is_active", False))
                joints = None
                if active:
                    joints = _to_builtin(safe_call(f"get_{side}_hand_tracking_state"))
                rows.append((f"hand.{side}", joints))
            parts = []
            for name, value in rows:
                if name == "head" or name.startswith("controller"):
                    ok = is_tracked_pose7(value)
                    if ok:
                        v = [float(x) for x in value[:7]]
                        parts.append(
                            f"{name}={'ok' if ok else 'bad'}"
                            f"({v[0]:+.3f},{v[1]:+.3f},{v[2]:+.3f})"
                        )
                    else:
                        parts.append(f"{name}=未追踪")
                else:
                    if isinstance(value, list) and value and is_tracked_pose7(value[0]):
                        v = [float(x) for x in value[0][:7]]
                        parts.append(
                            f"{name}=active(0:{v[0]:+.3f},{v[1]:+.3f},{v[2]:+.3f})"
                        )
                    else:
                        parts.append(f"{name}=inactive")
            log(f"[{stamp:5.1f}s] " + "  ".join(parts))
            while time.monotonic() - start < min(duration_s, stamp + period):
                time.sleep(0.02)
    finally:
        close = getattr(xrt, "close", None)
        if callable(close):
            try:
                close()
            except Exception:
                pass
    log(f"[INFO] pose-check 完成，共 {n} 次采样。")
    return 0
