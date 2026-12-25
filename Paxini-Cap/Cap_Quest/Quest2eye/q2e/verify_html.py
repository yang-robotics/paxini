"""Self-contained interactive HTML visualization for Quest2eye verify.

No external libraries / network needed: a small Canvas-2D 3D renderer draws
the Quest tracking origin, Quest pose frames, camera frames and reconstructed
checkerboards from the JSON emitted by ``verify.build_verification``.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from .io_utils import now_iso


def _build_payload(data: dict[str, Any]) -> dict[str, Any]:
    from . import board as board_mod
    from .verify import (
        board_outer_corners_board_frame,
        board_wireframe_board_frame,
    )

    spec = board_mod.BoardSpec.from_dict(data["board"])
    deviations = {d["sample_index"]: d for d in data["deviations"]}
    samples_payload = []
    for entry in data["samples"]:
        dev = deviations.get(entry["sample_index"], {})
        samples_payload.append(
            {
                "index": entry["sample_index"],
                "pose_T": np.asarray(entry["Q"], dtype=np.float64).tolist(),
                "cam_T": np.asarray(entry["T_origin_cam"], dtype=np.float64).tolist(),
                "board_T": np.asarray(entry["T_origin_board"], dtype=np.float64).tolist(),
                "reproj_rms_px": float(entry.get("reproj_rms_px", 0.0)),
                "rotation_deg": dev.get("rotation_deg"),
                "translation_mm": dev.get("translation_mm"),
            }
        )
    return {
        "session_dir": data["session_dir"],
        "result_path": data["result_path"],
        "generated_at": now_iso(),
        "board": spec.to_dict(),
        "stats": {
            "samples": len(data["samples"]),
            "skipped": len(data.get("skipped", [])),
            "rms_rotation_deg": data["rms_rotation_deg"],
            "rms_translation_mm": data["rms_translation_mm"],
            "max_rotation_deg": data["max_rotation_deg"],
            "max_translation_mm": data["max_translation_mm"],
            "corner_rms_mm": data["corner_rms_mm"],
            "corner_max_mm": data["corner_max_mm"],
            "mount_translation_mm": data["mount_translation_mm"],
            "rms_within": bool(
                data["rms_rotation_deg"] <= 1.0
                and data["rms_translation_mm"] <= 5.0
            ),
            "warnings": data.get("board_warnings", []),
        },
        "T_quest_to_cam": np.asarray(data["T_quest_to_cam"], dtype=np.float64).tolist(),
        "T_cam_to_quest": np.asarray(data["T_cam_to_quest"], dtype=np.float64).tolist(),
        "board_wireframe": [
            np.asarray(line, dtype=np.float64).tolist()
            for line in board_wireframe_board_frame(spec)
        ],
        "board_outer_corners": board_outer_corners_board_frame(spec).tolist(),
        "reference_board_T": np.asarray(
            data["reference_board_pose"], dtype=np.float64
        ).tolist(),
        "samples": samples_payload,
    }


def write_verify_html(data: dict[str, Any], out_path: str | Path) -> Path:
    """Write a standalone interactive 3D HTML verification page."""
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    payload = _build_payload(data)
    payload_json = json.dumps(payload, ensure_ascii=False, allow_nan=False)
    payload_json = payload_json.replace("</", "<\\/")
    html = _TEMPLATE.replace("__PAYLOAD__", payload_json)
    target.write_text(html, encoding="utf-8")
    return target


_TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Quest2eye 三维验证</title>
<style>
  :root {
    --bg: #f5f6f8;
    --panel: #ffffff;
    --text: #18202b;
    --muted: #647084;
    --border: #e2e6ec;
    --accent: #2563eb;
    --good: #16803c;
    --good-bg: #e8f6ec;
    --warn: #a15c00;
    --warn-bg: #fff3df;
    --bad: #b42318;
    --bad-bg: #fdecea;
    --x: #e15759;
    --y: #59a14f;
    --z: #4e79a7;
    --ray: #f28e2b;
    --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, "Liberation Mono", monospace;
    --sans: system-ui, -apple-system, "Segoe UI", "Noto Sans CJK SC", "Noto Sans SC", sans-serif;
  }
  @media (prefers-color-scheme: dark) {
    :root {
      --bg: #0f141b;
      --panel: #171e28;
      --text: #e7edf5;
      --muted: #9aa7b8;
      --border: #2a3442;
      --accent: #7cb0ff;
      --good: #7ee2a0;
      --good-bg: #123322;
      --warn: #ffd166;
      --warn-bg: #3a2a0e;
      --bad: #ff9e97;
      --bad-bg: #3b1815;
    }
  }
  * { box-sizing: border-box; }
  html, body { margin: 0; height: 100%; }
  body {
    background: var(--bg);
    color: var(--text);
    font-family: var(--sans);
    font-size: 14px;
    line-height: 1.45;
  }
  header {
    padding: 14px 20px 12px;
    border-bottom: 1px solid var(--border);
    background: var(--panel);
  }
  header h1 { margin: 0; font-size: 18px; font-weight: 650; }
  header .sub {
    margin-top: 4px;
    color: var(--muted);
    font-size: 12px;
    word-break: break-all;
  }
  main {
    display: flex;
    gap: 14px;
    padding: 14px;
    height: calc(100vh - 74px);
    min-height: 560px;
  }
  #stage {
    position: relative;
    flex: 1 1 auto;
    min-width: 0;
    border: 1px solid var(--border);
    border-radius: 10px;
    overflow: hidden;
    background: var(--panel);
  }
  #scene { display: block; width: 100%; height: 100%; touch-action: none; cursor: grab; }
  #scene.dragging { cursor: grabbing; }
  #hint {
    position: absolute;
    left: 10px;
    bottom: 8px;
    padding: 4px 8px;
    border-radius: 6px;
    background: color-mix(in srgb, var(--panel) 82%, transparent);
    color: var(--muted);
    font-size: 11px;
    pointer-events: none;
  }
  #badge {
    position: absolute;
    right: 10px;
    top: 10px;
    padding: 5px 10px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 600;
    border: 1px solid transparent;
  }
  #badge.good { color: var(--good); background: var(--good-bg); border-color: color-mix(in srgb, var(--good) 35%, transparent); }
  #badge.bad { color: var(--bad); background: var(--bad-bg); border-color: color-mix(in srgb, var(--bad) 35%, transparent); }
  aside {
    flex: 0 0 380px;
    overflow: auto;
    display: flex;
    flex-direction: column;
    gap: 12px;
    padding-right: 2px;
  }
  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 12px 14px;
  }
  .card h2 {
    margin: 0 0 8px;
    font-size: 13px;
    font-weight: 650;
    letter-spacing: .01em;
  }
  .card h2 small { font-weight: 400; color: var(--muted); margin-left: 6px; font-size: 11px; }
  .tiles { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .tile {
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 10px;
    background: color-mix(in srgb, var(--panel) 90%, var(--bg));
  }
  .tile .label { color: var(--muted); font-size: 11px; }
  .tile .value { font-size: 16px; font-weight: 650; font-variant-numeric: tabular-nums; margin-top: 2px; }
  .tile .unit { font-size: 11px; color: var(--muted); font-weight: 400; margin-left: 2px; }
  .controls label { display: flex; align-items: center; gap: 8px; margin: 6px 0; }
  .controls select {
    font: inherit;
    padding: 4px 6px;
    border-radius: 6px;
    border: 1px solid var(--border);
    background: var(--panel);
    color: var(--text);
  }
  .controls .row { display: flex; gap: 8px; margin-top: 8px; flex-wrap: wrap; }
  button {
    font: inherit;
    padding: 5px 10px;
    border-radius: 7px;
    border: 1px solid var(--border);
    background: var(--panel);
    color: var(--text);
    cursor: pointer;
  }
  button:hover { border-color: var(--accent); color: var(--accent); }
  table { border-collapse: collapse; width: 100%; }
  table.matrix td {
    font-family: var(--mono);
    font-size: 12px;
    padding: 2px 6px;
    text-align: right;
    font-variant-numeric: tabular-nums;
  }
  table.matrix td:last-child { color: var(--muted); }
  details summary { cursor: pointer; color: var(--muted); font-size: 12px; margin-top: 6px; }
  .note { color: var(--muted); font-size: 11.5px; margin: 8px 0 0; }
  .legend { display: grid; grid-template-columns: 1fr 1fr; gap: 5px 10px; font-size: 12px; }
  .legend .item { display: flex; align-items: center; gap: 6px; min-width: 0; }
  .legend .swatch { width: 20px; height: 0; border-top: 2px solid; flex: 0 0 auto; }
  .legend .swatch.thick { border-top-width: 3px; }
  .legend .swatch.dashed { border-top-style: dashed; }
  .legend .swatch.dotted { border-top-style: dotted; }
  .legend .swatch.box { height: 10px; border: 1px solid; border-radius: 2px; background: color-mix(in srgb, currentColor 22%, transparent); }
  .axes-key { display: flex; gap: 10px; margin-top: 8px; font-size: 12px; color: var(--muted); }
  .axes-key b { font-family: var(--mono); }
  .axes-key .x { color: var(--x); }
  .axes-key .y { color: var(--y); }
  .axes-key .z { color: var(--z); }
  table.samples { font-size: 12px; }
  table.samples th, table.samples td { padding: 4px 6px; border-bottom: 1px solid var(--border); text-align: right; }
  table.samples th:first-child, table.samples td:first-child { text-align: left; }
  table.samples tbody tr { cursor: pointer; }
  table.samples tbody tr:hover { background: color-mix(in srgb, var(--accent) 8%, transparent); }
  table.samples tbody tr.selected { background: color-mix(in srgb, var(--accent) 15%, transparent); font-weight: 600; }
  .warn-text { color: var(--warn); font-size: 12px; margin: 6px 0 0; }
  .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%; margin-right: 5px; vertical-align: 1px; }
  @media (max-width: 900px) {
    main { flex-direction: column; height: auto; }
    #stage { height: 62vh; min-height: 380px; }
    aside { flex: 1 1 auto; overflow: visible; }
  }
</style>
</head>
<body>
<header>
  <h1>Quest2eye 转换矩阵三维验证</h1>
  <div class="sub" id="subtitle"></div>
</header>
<main>
  <section id="stage">
    <canvas id="scene" aria-label="Quest 位姿坐标系、相机坐标系与棋盘格三维视图"></canvas>
    <div id="hint">拖动旋转 · 滚轮缩放 · Shift 或右键拖动平移 · 双击重置视角</div>
    <div id="badge"></div>
  </section>
  <aside>
    <section class="card">
      <div class="tiles" id="tiles"></div>
    </section>
    <section class="card controls">
      <h2>显示控制</h2>
      <label>查看样本坐标轴与视线
        <select id="sampleSelect"></select>
      </label>
      <label><input type="checkbox" id="allFrames"> 显示全部样本的坐标轴</label>
      <label><input type="checkbox" id="showBoards" checked> 显示各样本棋盘格轮廓</label>
      <label><input type="checkbox" id="showMeanBoard" checked> 显示棋盘格均值（粗线）</label>
      <label><input type="checkbox" id="showRays" checked> 显示相机到棋盘格的视线</label>
      <label><input type="checkbox" id="showOrigin" checked> 显示 Quest tracking 原点坐标轴</label>
      <div class="row">
        <button id="resetView">重置视角</button>
        <button id="savePng">导出截图 PNG</button>
      </div>
    </section>
    <section class="card">
      <h2>T_quest_to_cam <small>p_cam = T · p_quest_pose_frame（米）</small></h2>
      <table class="matrix" id="matrixTable"></table>
      <details>
        <summary>查看逆矩阵 T_cam_to_quest</summary>
        <table class="matrix" id="invMatrixTable"></table>
      </details>
      <p class="note">虚线坐标轴 = 样本的 Quest 被追踪物位姿坐标系 Q<sub>i</sub>；实线坐标轴 = 由结果矩阵算出的相机坐标系 Q<sub>i</sub>·T_cam_to_quest；棋盘格由 Q<sub>i</sub>·T_cam_to_quest·C<sub>i</sub> 重建。矩阵正确时所有样本的棋盘格轮廓应重合，相机 +Z（蓝轴）与橙色射线应指向棋盘格。</p>
    </section>
    <section class="card">
      <h2>图例</h2>
      <div class="legend">
        <div class="item"><span class="swatch thick" style="color:var(--text)"></span>Quest tracking 原点</div>
        <div class="item"><span class="swatch dashed" style="color:var(--muted)"></span>Quest 被追踪物位姿 Q<sub>i</sub></div>
        <div class="item"><span class="swatch thick" style="color:var(--text)"></span>相机坐标系（由 T 计算）</div>
        <div class="item"><span class="swatch dotted" style="color:var(--ray)"></span>相机→棋盘格视线</div>
        <div class="item"><span class="swatch" style="color:var(--muted)"></span>各样本棋盘格轮廓</div>
        <div class="item"><span class="swatch thick" style="color:var(--text)"></span>棋盘格均值</div>
      </div>
      <div class="axes-key">
        <span><b class="x">X</b> 红</span>
        <span><b class="y">Y</b> 绿</span>
        <span><b class="z">Z</b> 蓝</span>
        <span>坐标轴三色</span>
      </div>
    </section>
    <section class="card">
      <h2>样本残差</h2>
      <table class="samples">
        <thead><tr><th>#</th><th>旋转 °</th><th>平移 mm</th><th>PnP RMS px</th></tr></thead>
        <tbody id="sampleRows"></tbody>
      </table>
      <p class="warn-text" id="warnings"></p>
    </section>
  </aside>
</main>
<script>
const DATA = __PAYLOAD__;
</script>
<script>
"use strict";
(function () {
  const $ = (id) => document.getElementById(id);
  const samples = DATA.samples.slice().sort((a, b) => a.index - b.index);
  const SAMPLE_COLORS = [
    "#4e79a7", "#f28e2b", "#e15759", "#76b7b2", "#59a14f",
    "#edc948", "#b07aa1", "#ff9da7", "#9c755f", "#bab0ac",
    "#1f77b4", "#9467bd", "#8c564b", "#17becf", "#bcbd22"
  ];
  const AXIS = ["#e15759", "#59a14f", "#4e79a7"];

  const state = {
    selectedIndex: samples.length ? samples[0].index : 0,
    allFrames: false,
    showBoards: true,
    showMeanBoard: true,
    showRays: true,
    showOrigin: true,
    yaw: 0.62,
    pitch: 0.42,
    dist: 2.0,
    target: [0, 0, 0],
    boundsRadius: 1.0
  };

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
  const len = (a) => Math.hypot(a[0], a[1], a[2]);
  const normalize = (a) => { const n = len(a) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
  const transformPoint = (T, p) => [
    T[0][0] * p[0] + T[0][1] * p[1] + T[0][2] * p[2] + T[0][3],
    T[1][0] * p[0] + T[1][1] * p[1] + T[1][2] * p[2] + T[1][3],
    T[2][0] * p[0] + T[2][1] * p[1] + T[2][2] * p[2] + T[2][3]
  ];
  const translation = (T) => [T[0][3], T[1][3], T[2][3]];
  const axisDir = (T, k) => [T[0][k], T[1][k], T[2][k]];
  const IDENTITY = [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];

  function computeBounds() {
    const pts = [[0, 0, 0]];
    for (const s of samples) {
      pts.push(translation(s.pose_T));
      pts.push(translation(s.cam_T));
      for (const c of DATA.board_outer_corners) pts.push(transformPoint(s.board_T, c));
    }
    for (const c of DATA.board_outer_corners) pts.push(transformPoint(DATA.reference_board_T, c));
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (const p of pts) {
      for (let k = 0; k < 3; k++) {
        if (p[k] < min[k]) min[k] = p[k];
        if (p[k] > max[k]) max[k] = p[k];
      }
    }
    const center = [(min[0] + max[0]) / 2, (min[1] + max[1]) / 2, (min[2] + max[2]) / 2];
    let radius = 0;
    for (const p of pts) radius = Math.max(radius, len(sub(p, center)));
    return { center, radius: Math.max(radius * 1.05, 0.2) };
  }

  const bounds = computeBounds();
  state.target = bounds.center.slice();
  state.boundsRadius = bounds.radius;
  const FOV = 45 * Math.PI / 180;

  function resetView() {
    state.yaw = 0.62;
    state.pitch = 0.42;
    state.target = bounds.center.slice();
    state.dist = bounds.radius / Math.sin(FOV / 2) * 0.86;
    render();
  }

  const canvas = $("scene");
  const ctx = canvas.getContext("2d");
  let viewport = { w: 800, h: 600, eye: [0, 0, 0], right: [1, 0, 0], up: [0, 1, 0], forward: [0, 0, -1], focal: 600 };

  function updateViewport() {
    const rect = canvas.getBoundingClientRect();
    viewport.w = Math.max(1, Math.floor(rect.width));
    viewport.h = Math.max(1, Math.floor(rect.height));
    const cp = Math.cos(state.pitch), sp = Math.sin(state.pitch);
    const cy = Math.cos(state.yaw), sy = Math.sin(state.yaw);
    const dir = [cp * sy, sp, cp * cy];
    const eye = add(state.target, mul(dir, state.dist));
    let forward = normalize(sub(state.target, eye));
    let right = cross(forward, [0, 1, 0]);
    if (len(right) < 1e-6) right = [1, 0, 0];
    right = normalize(right);
    const up = cross(right, forward);
    const focal = 0.5 * Math.min(viewport.w, viewport.h) / Math.tan(FOV / 2);
    viewport.eye = eye;
    viewport.right = right;
    viewport.up = up;
    viewport.forward = forward;
    viewport.focal = focal;
  }

  function project(p) {
    const v = sub(p, viewport.eye);
    const z = dot(v, viewport.forward);
    if (z <= 0.03) return null;
    const x = dot(v, viewport.right);
    const y = dot(v, viewport.up);
    return {
      x: viewport.w / 2 + viewport.focal * x / z,
      y: viewport.h / 2 - viewport.focal * y / z,
      z
    };
  }

  function themeColors() {
    const dark = window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches;
    if (dark) {
      return {
        bg: "#0f141b", text: "#e7edf5", muted: "#9aa7b8",
        boardMean: "#f3f4f6", ray: "#ffb454", labelBg: "rgba(15,20,27,0.78)"
      };
    }
    return {
      bg: "#ffffff", text: "#18202b", muted: "#647084",
      boardMean: "#111827", ray: "#e07b00", labelBg: "rgba(255,255,255,0.82)"
    };
  }

  function drawPolyline(points, color, width, alpha, dash) {
    if (!points.length) return;
    const pts = [];
    for (const p of points) {
      const s = project(p);
      pts.push(s);
    }
    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash || []);
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.beginPath();
    let pen = false;
    for (const s of pts) {
      if (!s) { pen = false; continue; }
      if (!pen) { ctx.moveTo(s.x, s.y); pen = true; }
      else ctx.lineTo(s.x, s.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawSegment(a, b, color, width, alpha, dash) {
    drawPolyline([a, b], color, width, alpha, dash);
  }

  function drawFrame(T, length, width, dashed, alpha, colors, tc) {
    const origin = translation(T);
    for (let k = 0; k < 3; k++) {
      const end = add(origin, mul(axisDir(T, k), length));
      drawSegment(origin, end, colors[k], width, alpha, dashed ? [6, 5] : []);
      const s = project(end);
      if (s) {
        ctx.save();
        ctx.globalAlpha = alpha;
        ctx.fillStyle = colors[k];
        ctx.beginPath();
        ctx.arc(s.x, s.y, width * 1.15, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }
  }

  function drawLabel(p, text, tc, color) {
    const s = project(p);
    if (!s) return;
    ctx.save();
    ctx.font = "12px system-ui, sans-serif";
    ctx.textBaseline = "middle";
    const metrics = ctx.measureText(text);
    const x = s.x + 6, y = s.y - 12;
    ctx.fillStyle = tc.labelBg;
    ctx.fillRect(x - 3, y - 8, metrics.width + 6, 16);
    ctx.fillStyle = color;
    ctx.fillText(text, x, y);
    ctx.restore();
  }

  function render() {
    const tc = themeColors();
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const cssW = Math.max(1, Math.floor(rect.width));
    const cssH = Math.max(1, Math.floor(rect.height));
    if (canvas.width !== Math.floor(cssW * dpr) || canvas.height !== Math.floor(cssH * dpr)) {
      canvas.width = Math.floor(cssW * dpr);
      canvas.height = Math.floor(cssH * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = tc.bg;
    ctx.fillRect(0, 0, cssW, cssH);
    updateViewport();

    const axisLen = Math.max(bounds.radius * 0.22, 0.05);
    const frames = state.allFrames
      ? samples
      : [samples.find((s) => s.index === state.selectedIndex) || samples[0]];

    // 1. per-sample checkerboard outlines
    if (state.showBoards) {
      for (let i = 0; i < samples.length; i++) {
        const s = samples[i];
        const color = SAMPLE_COLORS[i % SAMPLE_COLORS.length];
        const strong = !state.allFrames && s.index === state.selectedIndex;
        for (const line of DATA.board_wireframe) {
          const world = line.map((p) => transformPoint(s.board_T, p));
          drawPolyline(world, color, strong ? 1.3 : 1.0, strong ? 0.85 : 0.45, []);
        }
      }
    }

    // 2. mean/reference board
    if (state.showMeanBoard) {
      for (const line of DATA.board_wireframe) {
        const world = line.map((p) => transformPoint(DATA.reference_board_T, p));
        drawPolyline(world, tc.boardMean, 2.2, 0.95, []);
      }
    }

    // 3. camera rays to board corners
    if (state.showRays) {
      for (const s of frames) {
        const camO = translation(s.cam_T);
        for (const c of DATA.board_outer_corners) {
          const corner = transformPoint(s.board_T, c);
          drawSegment(camO, corner, tc.ray, 1.2, 0.8, [2, 3]);
        }
      }
    }

    // 4. tracking origin axes
    if (state.showOrigin) {
      drawFrame(IDENTITY, axisLen * 1.2, 3.4, false, 1.0, AXIS, tc);
      drawLabel([0, 0, 0], "O", tc, tc.text);
    }

    // 5. Quest pose frame + camera frame (selected or all)
    for (const s of frames) {
      drawFrame(s.pose_T, axisLen * 0.9, 2.2, true, 0.95, AXIS, tc);
      drawFrame(s.cam_T, axisLen, 2.9, false, 1.0, AXIS, tc);
      drawLabel(translation(s.pose_T), "Q#" + s.index, tc, tc.muted);
      drawLabel(translation(s.cam_T), "C#" + s.index, tc, tc.ray);
    }

    // faint frame border/axes info
    ctx.save();
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillStyle = tc.muted;
    ctx.textBaseline = "top";
    ctx.fillText(
      "samples=" + DATA.stats.samples +
      "   RMS=" + DATA.stats.rms_rotation_deg.toFixed(2) + "° / " +
      DATA.stats.rms_translation_mm.toFixed(2) + " mm" +
      "   axes: X=red Y=green Z=blue",
      12, 10
    );
    ctx.restore();
  }

  // ------------------------- UI / DOM -------------------------
  function fmt(v, digits) {
    return (v === null || v === undefined || !isFinite(Number(v))) ? "–" : Number(v).toFixed(digits);
  }

  function buildUI() {
    const st = DATA.stats;
    $("subtitle").textContent =
      "会话：" + DATA.session_dir + "  ·  结果：" + DATA.result_path +
      "  ·  棋盘格 " + DATA.board.cols + "×" + DATA.board.rows +
      " × " + DATA.board.square_m + " m  ·  生成 " + DATA.generated_at;
    const tileData = [
      ["样本数", String(st.samples), "", ""],
      ["RMS 旋转", fmt(st.rms_rotation_deg, 3), "°", st.rms_rotation_deg <= 1 ? "ok" : "bad"],
      ["RMS 平移", fmt(st.rms_translation_mm, 2), "mm", st.rms_translation_mm <= 5 ? "ok" : "bad"],
      ["最大旋转", fmt(st.max_rotation_deg, 3), "°", ""],
      ["最大平移", fmt(st.max_translation_mm, 2), "mm", ""],
      ["角点散布 RMS", fmt(st.corner_rms_mm, 2), "mm", ""],
      ["棋盘格角点最大", fmt(st.corner_max_mm, 2), "mm", ""],
      ["手柄→相机距离", fmt(st.mount_translation_mm, 1), "mm", ""]
    ];
    const tiles = $("tiles");
    tiles.textContent = "";
    for (const [label, value, unit, cls] of tileData) {
      const el = document.createElement("div");
      el.className = "tile";
      const l = document.createElement("div"); l.className = "label"; l.textContent = label;
      const v = document.createElement("div"); v.className = "value"; v.textContent = value;
      if (unit) { const u = document.createElement("span"); u.className = "unit"; u.textContent = unit; v.appendChild(u); }
      if (cls === "ok") v.style.color = "var(--good)";
      if (cls === "bad") v.style.color = "var(--bad)";
      el.appendChild(l); el.appendChild(v); tiles.appendChild(el);
    }
    const badge = $("badge");
    badge.textContent = "G4 判据 (RMS < 1° / 5 mm)：" + (st.rms_within ? "通过" : "未通过");
    badge.className = st.rms_within ? "good" : "bad";

    const matTable = $("matrixTable");
    const invTable = $("invMatrixTable");
    const fillMatrix = (table, M) => {
      table.textContent = "";
      for (let r = 0; r < 4; r++) {
        const tr = document.createElement("tr");
        for (let c = 0; c < 4; c++) {
          const td = document.createElement("td");
          td.textContent = Math.abs(Number(M[r][c])) < 1e-12 ? "0" : Number(M[r][c]).toFixed(6);
          tr.appendChild(td);
        }
        table.appendChild(tr);
      }
    };
    fillMatrix(matTable, DATA.T_quest_to_cam);
    fillMatrix(invTable, DATA.T_cam_to_quest);

    const select = $("sampleSelect");
    select.textContent = "";
    for (const s of samples) {
      const opt = document.createElement("option");
      opt.value = String(s.index);
      opt.textContent = "#" + s.index;
      select.appendChild(opt);
    }
    select.value = String(state.selectedIndex);
    select.addEventListener("change", () => {
      state.selectedIndex = Number(select.value);
      syncSampleRows();
      render();
    });

    const rows = $("sampleRows");
    rows.textContent = "";
    for (const s of samples) {
      const tr = document.createElement("tr");
      tr.dataset.index = String(s.index);
      const td0 = document.createElement("td");
      const dotEl = document.createElement("span");
      dotEl.className = "dot";
      dotEl.style.background = SAMPLE_COLORS[samples.indexOf(s) % SAMPLE_COLORS.length];
      td0.appendChild(dotEl);
      td0.appendChild(document.createTextNode("#" + s.index));
      tr.appendChild(td0);
      for (const val of [fmt(s.rotation_deg, 3), fmt(s.translation_mm, 2), fmt(s.reproj_rms_px, 2)]) {
        const td = document.createElement("td");
        td.textContent = val;
        tr.appendChild(td);
      }
      tr.addEventListener("click", () => {
        state.selectedIndex = s.index;
        select.value = String(s.index);
        syncSampleRows();
        render();
      });
      rows.appendChild(tr);
    }
    syncSampleRows();

    const warnings = st.warnings && st.warnings.length ? st.warnings.join("；") : "";
    $("warnings").textContent = warnings;

    const bindCheck = (id, key) => {
      const el = $(id);
      el.checked = !!state[key];
      el.addEventListener("change", () => { state[key] = el.checked; render(); });
    };
    bindCheck("allFrames", "allFrames");
    bindCheck("showBoards", "showBoards");
    bindCheck("showMeanBoard", "showMeanBoard");
    bindCheck("showRays", "showRays");
    bindCheck("showOrigin", "showOrigin");
    $("sampleSelect").disabled = false;
    $("resetView").addEventListener("click", resetView);
    $("savePng").addEventListener("click", () => {
      render();
      const a = document.createElement("a");
      a.download = "quest2eye_verify.png";
      a.href = canvas.toDataURL("image/png");
      a.click();
    });
  }

  function syncSampleRows() {
    for (const tr of $("sampleRows").querySelectorAll("tr")) {
      tr.classList.toggle("selected", Number(tr.dataset.index) === state.selectedIndex);
    }
  }

  // ------------------------- interactions -------------------------
  let drag = null;
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointerdown", (e) => {
    canvas.setPointerCapture(e.pointerId);
    drag = { id: e.pointerId, x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey };
    canvas.classList.add("dragging");
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!drag || drag.id !== e.pointerId) return;
    const dx = e.clientX - drag.x;
    const dy = e.clientY - drag.y;
    drag.x = e.clientX;
    drag.y = e.clientY;
    if (drag.pan) {
      const scale = state.dist / Math.max(viewport.focal, 1);
      const delta = add(mul(viewport.right, -dx * scale), mul(viewport.up, dy * scale));
      state.target = add(state.target, delta);
    } else {
      state.yaw -= dx * 0.008;
      state.pitch = clamp(state.pitch + dy * 0.008, -1.45, 1.45);
    }
    render();
  });
  const endDrag = (e) => {
    if (drag && drag.id === e.pointerId) drag = null;
    canvas.classList.remove("dragging");
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);
  canvas.addEventListener("dblclick", resetView);
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    state.dist = clamp(state.dist * Math.exp(e.deltaY * 0.001), state.boundsRadius * 0.15, state.boundsRadius * 40);
    render();
  }, { passive: false });
  window.addEventListener("resize", render);
  if (window.matchMedia) {
    const mq = window.matchMedia("(prefers-color-scheme: dark)");
    if (mq.addEventListener) mq.addEventListener("change", render);
  }

  buildUI();
  resetView();
})();
</script>
</body>
</html>
"""
