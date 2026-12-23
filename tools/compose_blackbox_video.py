#!/usr/bin/env python3
"""
ESP32-CAM 航模黑匣子后期合成脚本

功能：
  1. 读取 TF 卡飞行目录中的 telemetry.csv 与序列帧 JPEG（自动跳过炸机断电导致的残缺尾行或损坏尾帧）
  2. 在画面叠加航电风格 HUD：
     - 中央人工地平线（Roll 倾斜 + Pitch 俯仰刻度 + 固定飞机基准十字）
     - 左上角时间戳、Roll / Pitch / Yaw、实时合过载 G 值与历史峰值 Max G
     - 右下角近 3 秒 50Hz 过载 G 值实时波形（超过 3.5G 自动标红预警）
  3. 按真实时间戳节奏合成为流畅的标准 MP4 复盘视频

用法示例：
  python compose_blackbox_video.py E:\\flight_001 -o flight_001_hud.mp4
  python compose_blackbox_video.py E:\\flight_001 --fps 15 --no-hud
"""

import argparse
import csv
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


def load_telemetry(csv_path: Path) -> List[Dict]:
    """容错读取 telemetry.csv，自动忽略因炸机断电截断的不完整尾行。"""
    rows: List[Dict] = []
    skipped = 0
    with csv_path.open("r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                ts = int(row["timestamp_ms"])
                ax = float(row["ax"])
                ay = float(row["ay"])
                az = float(row["az"])
                gx = float(row["gx"])
                gy = float(row["gy"])
                gz = float(row["gz"])
                roll = float(row["roll"])
                pitch = float(row["pitch"])
                yaw = float(row["yaw"])
                img_file = (row.get("img_file") or "").strip()
                g_total = math.sqrt(ax * ax + ay * ay + az * az)
                rows.append(
                    {
                        "timestamp_ms": ts,
                        "ax": ax,
                        "ay": ay,
                        "az": az,
                        "gx": gx,
                        "gy": gy,
                        "gz": gz,
                        "roll": roll,
                        "pitch": pitch,
                        "yaw": yaw,
                        "g_total": g_total,
                        "img_file": img_file,
                    }
                )
            except (KeyError, TypeError, ValueError):
                skipped += 1
    if skipped > 0:
        print(f"[WARN] 跳过 {skipped} 行不完整或损坏的 CSV 数据（常见于炸机瞬间断电）")
    rows.sort(key=lambda r: r["timestamp_ms"])
    return rows


def match_frames(flight_dir: Path, rows: List[Dict]) -> List[Tuple[Path, int, int]]:
    """
    返回按时间排序的 (jpg_path, timestamp_ms, telemetry_row_idx) 列表。
    同时兼容 CSV 中记录的 img_file 以及目录中存在但尚未刷进 CSV 的最新序列帧。
    """
    by_name: Dict[str, Tuple[int, int]] = {}
    for idx, r in enumerate(rows):
        if r["img_file"]:
            by_name[r["img_file"]] = (r["timestamp_ms"], idx)

    ts_array = np.array([r["timestamp_ms"] for r in rows], dtype=np.int64) if rows else np.array([], dtype=np.int64)
    matched: List[Tuple[Path, int, int]] = []

    for jpg in sorted(flight_dir.glob("*.jpg")):
        if jpg.name in by_name:
            ts, row_idx = by_name[jpg.name]
            matched.append((jpg, ts, row_idx))
        else:
            # 尝试从文件名 00125400.jpg 解析毫秒时间戳并匹配最近一行遥测
            try:
                ts = int(jpg.stem)
            except ValueError:
                continue
            if len(ts_array) > 0:
                row_idx = int(np.argmin(np.abs(ts_array - ts)))
            else:
                row_idx = -1
            matched.append((jpg, ts, row_idx))

    matched.sort(key=lambda item: item[1])
    return matched


def draw_artificial_horizon(
    frame: np.ndarray,
    roll_deg: float,
    pitch_deg: float,
    color: Tuple[int, int, int] = (0, 255, 100),
) -> None:
    """在画面中心绘制航空 HUD 人工地平线（含 Roll 旋转、Pitch 俯仰阶梯与固定准星）。"""
    h, w = frame.shape[:2]
    cx, cy = w // 2, h // 2
    px_per_deg = h * 0.008  # 每度俯仰对应的像素偏移

    # 旋转角：飞机向右滚转(+roll)时，视野中的地平线相对逆时针旋转(-roll)
    rad = math.radians(-roll_deg)
    cos_r = math.cos(rad)
    sin_r = math.sin(rad)

    def to_screen(local_x: float, local_y: float) -> Tuple[int, int]:
        # local_y 向下为正；抬头(+pitch)时地平线向下移(+pitch * px_per_deg)
        rx = local_x * cos_r - local_y * sin_r
        ry = local_x * sin_r + local_y * cos_r
        return int(round(cx + rx)), int(round(cy + ry))

    # 绘制主地平线 (0°) 与 ±10° / ±20° 俯仰刻度线
    pitch_offset = pitch_deg * px_per_deg
    for deg in (-20, -10, 0, 10, 20):
        ly = pitch_offset - deg * px_per_deg
        if abs(ly) > h * 0.38:
            continue
        if deg == 0:
            half_len = int(w * 0.22)
            gap = 28
            p1 = to_screen(-half_len, ly)
            p2 = to_screen(-gap, ly)
            p3 = to_screen(gap, ly)
            p4 = to_screen(half_len, ly)
            cv2.line(frame, p1, p2, color, 2, cv2.LINE_AA)
            cv2.line(frame, p3, p4, color, 2, cv2.LINE_AA)
        else:
            half_len = int(w * 0.10)
            gap = 22
            tick_h = 6 if deg > 0 else -6
            # 左侧刻度
            l1 = to_screen(-half_len, ly)
            l2 = to_screen(-gap, ly)
            l_tick = to_screen(-half_len, ly + tick_h)
            cv2.line(frame, l1, l2, color, 1, cv2.LINE_AA)
            cv2.line(frame, l1, l_tick, color, 1, cv2.LINE_AA)
            # 右侧刻度
            r1 = to_screen(gap, ly)
            r2 = to_screen(half_len, ly)
            r_tick = to_screen(half_len, ly + tick_h)
            cv2.line(frame, r1, r2, color, 1, cv2.LINE_AA)
            cv2.line(frame, r2, r_tick, color, 1, cv2.LINE_AA)
            # 角度标签
            lbl_pt = to_screen(half_len + 6, ly + 4)
            cv2.putText(
                frame,
                f"{deg:+d}",
                lbl_pt,
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                color,
                1,
                cv2.LINE_AA,
            )

    # 画面正中央固定飞机准星（醒目黄色）
    reticle_color = (0, 230, 255)
    cv2.line(frame, (cx - 20, cy), (cx - 7, cy), reticle_color, 2, cv2.LINE_AA)
    cv2.line(frame, (cx + 7, cy), (cx + 20, cy), reticle_color, 2, cv2.LINE_AA)
    cv2.line(frame, (cx - 7, cy), (cx, cy + 7), reticle_color, 2, cv2.LINE_AA)
    cv2.line(frame, (cx + 7, cy), (cx, cy + 7), reticle_color, 2, cv2.LINE_AA)
    cv2.circle(frame, (cx, cy), 2, reticle_color, -1, cv2.LINE_AA)


def draw_g_sparkline(
    frame: np.ndarray,
    rows: List[Dict],
    cur_idx: int,
    window_ms: int = 3000,
) -> None:
    """在右下角绘制最近 3 秒的合过载 G 值曲线。"""
    if cur_idx < 0 or not rows:
        return
    h, w = frame.shape[:2]
    box_w, box_h = 180, 68
    x0 = w - box_w - 12
    y0 = h - box_h - 12

    overlay = frame.copy()
    cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (15, 15, 15), -1)
    cv2.addWeighted(overlay, 0.55, frame, 0.45, 0, frame)
    cv2.rectangle(frame, (x0, y0), (x0 + box_w, y0 + box_h), (80, 200, 120), 1)

    t_end = rows[cur_idx]["timestamp_ms"]
    t_start = t_end - window_ms

    pts = []
    max_g_win = 1.0
    # 向前扫描窗口内的 50Hz 采样点
    i = cur_idx
    while i >= 0 and rows[i]["timestamp_ms"] >= t_start:
        g_val = rows[i]["g_total"]
        if g_val > max_g_win:
            max_g_win = g_val
        px = x0 + int((rows[i]["timestamp_ms"] - t_start) / max(1, window_ms) * (box_w - 8)) + 4
        # 纵轴范围 0 ~ 6G
        g_clamped = min(6.0, max(0.0, g_val))
        py = y0 + box_h - 6 - int((g_clamped / 6.0) * (box_h - 20))
        pts.append((px, py))
        i -= 1

    # 1G 参考虚线
    y_1g = y0 + box_h - 6 - int((1.0 / 6.0) * (box_h - 20))
    cv2.line(frame, (x0 + 4, y_1g), (x0 + box_w - 4, y_1g), (90, 90, 90), 1)

    if len(pts) >= 2:
        pts.reverse()
        line_color = (0, 80, 255) if max_g_win >= 3.5 else (0, 255, 120)
        cv2.polylines(frame, [np.array(pts, dtype=np.int32)], False, line_color, 1, cv2.LINE_AA)

    cv2.putText(
        frame,
        f"G-TRACE (3s)  PK:{max_g_win:.1f}G",
        (x0 + 6, y0 + 13),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.36,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )


def draw_hud(
    frame: np.ndarray,
    sample: Dict,
    t0_ms: int,
    max_g_so_far: float,
    rows: List[Dict],
    cur_idx: int,
) -> None:
    """绘制完整 HUD 叠加层。"""
    draw_artificial_horizon(frame, sample["roll"], sample["pitch"])

    # 左上角半透明遥测信息栏
    overlay = frame.copy()
    cv2.rectangle(overlay, (10, 10), (235, 118), (15, 15, 15), -1)
    cv2.addWeighted(overlay, 0.55, frame, 0.45, 0, frame)

    rel_s = max(0.0, (sample["timestamp_ms"] - t0_ms) / 1000.0)
    mins = int(rel_s // 60)
    secs = rel_s - mins * 60

    g_cur = sample["g_total"]
    g_color = (0, 80, 255) if g_cur >= 3.5 else (0, 255, 120)

    lines = [
        (f"T+ {mins:02d}:{secs:06.3f}", (255, 255, 255)),
        (f"ROLL : {sample['roll']:+6.1f} deg", (0, 255, 120)),
        (f"PITCH: {sample['pitch']:+6.1f} deg", (0, 255, 120)),
        (f"YAW  : {sample['yaw']:+6.1f} deg", (200, 230, 255)),
        (f"LOAD : {g_cur:4.2f} G  (MAX {max_g_so_far:.2f}G)", g_color),
    ]
    for idx, (text, col) in enumerate(lines):
        cv2.putText(
            frame,
            text,
            (18, 30 + idx * 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            col,
            1,
            cv2.LINE_AA,
        )

    draw_g_sparkline(frame, rows, cur_idx)


def compose_video(
    flight_dir: Path,
    output_path: Path,
    out_fps: Optional[float],
    enable_hud: bool,
) -> None:
    csv_path = flight_dir / "telemetry.csv"
    if not csv_path.exists():
        sys.exit(f"[ERROR] 找不到遥测文件: {csv_path}")

    rows = load_telemetry(csv_path)
    frames = match_frames(flight_dir, rows)
    if not frames:
        sys.exit(f"[ERROR] 目录 {flight_dir} 中未找到任何 .jpg 序列帧")

    # 读取第一张有效图片确定分辨率
    first_img = None
    for jpg_path, _, _ in frames:
        img = cv2.imread(str(jpg_path))
        if img is not None:
            first_img = img
            break
    if first_img is None:
        sys.exit("[ERROR] 所有 JPEG 文件均无法解码")

    h, w = first_img.shape[:2]
    t0_ms = frames[0][1]
    t_end_ms = frames[-1][1]
    duration_s = max(0.1, (t_end_ms - t0_ms) / 1000.0)
    avg_src_fps = len(frames) / duration_s

    # 默认输出帧率：按源平均帧率并夹紧在 8~24 FPS，确保播放器流畅兼容
    target_fps = out_fps if out_fps and out_fps > 0 else max(8.0, min(24.0, round(avg_src_fps, 1)))
    frame_period_ms = 1000.0 / target_fps

    output_path.parent.mkdir(parents=True, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(output_path), fourcc, target_fps, (w, h))
    if not writer.isOpened():
        sys.exit(f"[ERROR] 无法创建输出视频文件: {output_path}")

    print(
        f"[INFO] 开始合成: {len(frames)} 张序列帧 | 时长 {duration_s:.2f}s | "
        f"源均帧率 {avg_src_fps:.1f} FPS -> 输出 {target_fps:.1f} FPS ({w}x{h})"
    )

    # 预先计算截至每一帧的历史最大 G 值
    max_g_prefix: List[float] = []
    cur_max_g = 0.0
    for r in rows:
        if r["g_total"] > cur_max_g:
            cur_max_g = r["g_total"]
        max_g_prefix.append(cur_max_g)

    corrupted_jpgs = 0
    written_video_frames = 0
    next_out_t = float(t0_ms)

    for idx, (jpg_path, ts_ms, row_idx) in enumerate(frames):
        img = cv2.imread(str(jpg_path))
        if img is None:
            corrupted_jpgs += 1
            continue
        if img.shape[1] != w or img.shape[0] != h:
            img = cv2.resize(img, (w, h))

        if enable_hud and row_idx >= 0:
            draw_hud(img, rows[row_idx], t0_ms, max_g_prefix[row_idx], rows, row_idx)

        # 按真实时间戳节奏写入（若两帧间隔较长则补帧，保持 1:1 真实播放速度）
        next_frame_ts = frames[idx + 1][1] if idx + 1 < len(frames) else ts_ms + int(frame_period_ms)
        if next_out_t < ts_ms:
            next_out_t = float(ts_ms)
        wrote_any = False
        while next_out_t < next_frame_ts:
            writer.write(img)
            written_video_frames += 1
            next_out_t += frame_period_ms
            wrote_any = True
        if not wrote_any:
            writer.write(img)
            written_video_frames += 1

    writer.release()

    max_roll = max((abs(r["roll"]) for r in rows), default=0.0)
    max_pitch = max((abs(r["pitch"]) for r in rows), default=0.0)
    print(f"[DONE] 视频已生成: {output_path}")
    print(
        f"[SUMMARY] 有效视频帧: {written_video_frames} | 跳过损坏帧: {corrupted_jpgs} | "
        f"峰值过载: {cur_max_g:.2f} G | 最大滚转: {max_roll:.1f}° | 最大俯仰: {max_pitch:.1f}°"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32-CAM 航模黑匣子序列帧 + 姿态 HUD 视频合成工具")
    parser.add_argument("flight_dir", type=Path, help="TF 卡中的单次飞行目录，例如 E:\\flight_001")
    parser.add_argument("-o", "--output", type=Path, default=None, help="输出 MP4 路径（默认保存在飞行目录旁）")
    parser.add_argument("--fps", type=float, default=None, help="指定输出 MP4 帧率（默认按真实时间戳自动匹配）")
    parser.add_argument("--no-hud", action="store_true", help="关闭人工地平线与遥测 HUD 叠加")
    args = parser.parse_args()

    flight_dir: Path = args.flight_dir.resolve()
    if not flight_dir.is_dir():
        sys.exit(f"[ERROR] 目录不存在: {flight_dir}")

    output_path = args.output
    if output_path is None:
        output_path = flight_dir.parent / f"{flight_dir.name}_hud.mp4"

    compose_video(flight_dir, output_path, args.fps, enable_hud=not args.no_hud)


if __name__ == "__main__":
    main()
