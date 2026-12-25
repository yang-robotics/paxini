"""Small JSON / path helpers shared by the Quest2eye commands."""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import time
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np


def now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def timestamp_tag() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_json(path: str | Path) -> Any:
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def write_json_atomic(path: str | Path, data: Any) -> None:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(f".{target.name}.tmp_{os.getpid()}_{time.monotonic_ns()}")
    text = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, target)


def make_unique_dir(base: Path) -> Path:
    """Create ``base`` or ``base_2``, ``base_3`` ... if it already exists."""
    candidate = base
    suffix = 2
    while candidate.exists():
        candidate = base.with_name(f"{base.name}_{suffix}")
        suffix += 1
    candidate.mkdir(parents=True, exist_ok=False)
    return candidate


def prepare_output_dir(path: str | Path, overwrite: bool = False) -> Path:
    target = Path(path)
    if target.exists():
        if not target.is_dir():
            raise RuntimeError(f"输出路径已存在且不是目录：{target}")
        if any(target.iterdir()):
            if not overwrite:
                raise RuntimeError(
                    f"输出目录非空：{target}。换一个目录，或加 --overwrite 覆盖。"
                )
            shutil.rmtree(target)
    target.mkdir(parents=True, exist_ok=True)
    return target


def _finite_array(values: Any, shape: tuple[int, ...], name: str) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64)
    if arr.shape != shape:
        raise ValueError(f"intrinsics 字段 {name} 形状应为 {shape}，实际 {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"intrinsics 字段 {name} 含非有限值")
    return arr


def normalize_intrinsics(data: dict[str, Any], source: str = "") -> dict[str, Any]:
    """Validate and normalise an intrinsics JSON dict into numpy form."""
    if not isinstance(data, dict):
        raise ValueError(f"intrinsics 文件格式无效：{source}")
    K = _finite_array(data.get("K"), (3, 3), "K")
    dist_raw = np.asarray(data.get("dist"), dtype=np.float64).reshape(-1)
    if dist_raw.size < 4 or dist_raw.size > 14 or not np.all(np.isfinite(dist_raw)):
        raise ValueError(f"intrinsics 字段 dist 长度应为 4..14 且有限，实际 {dist_raw.size}")
    width = data.get("width")
    height = data.get("height")
    if width is None or height is None:
        size = data.get("image_size")
        if isinstance(size, (list, tuple)) and len(size) == 2:
            width, height = size
    try:
        width_i, height_i = int(width), int(height)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"intrinsics 缺少有效的 width/height：{source}") from exc
    if width_i <= 0 or height_i <= 0:
        raise ValueError(f"intrinsics width/height 必须为正：{source}")
    rms = data.get("rms_px")
    try:
        rms_f = float(rms) if rms is not None else None
    except (TypeError, ValueError):
        rms_f = None
    if rms_f is not None and not math.isfinite(rms_f):
        rms_f = None
    return {
        "K": K,
        "dist": dist_raw,
        "width": width_i,
        "height": height_i,
        "rms_px": rms_f,
        "board": data.get("board"),
        "camera": data.get("camera"),
        "raw": data,
    }


def load_intrinsics(path: str | Path) -> dict[str, Any]:
    data = read_json(path)
    result = normalize_intrinsics(data, str(path))
    result["path"] = str(Path(path).resolve())
    return result


def intrinsics_to_dict(normalized: dict[str, Any]) -> dict[str, Any]:
    """Serialisable snapshot stored inside session.json."""
    return {
        "K": np.asarray(normalized["K"], dtype=np.float64).tolist(),
        "dist": np.asarray(normalized["dist"], dtype=np.float64).tolist(),
        "width": int(normalized["width"]),
        "height": int(normalized["height"]),
        "rms_px": normalized.get("rms_px"),
    }
