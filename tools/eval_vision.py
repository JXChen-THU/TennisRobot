#!/usr/bin/env python3
"""Offline evaluator mirroring akars/src/vision.rs on real-car calibration frames.

Usage:
    python tools/eval_vision.py
    python tools/eval_vision.py --config akars.toml --dir tools/calib_samples
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import struct
import tomllib
from pathlib import Path

try:
    from PIL import Image
except ImportError:
    Image = None


def load_rgb(path: str) -> tuple[int, int, list[tuple[int, int, int]]]:
    if path.lower().endswith(".bmp"):
        data = open(path, "rb").read()
        off = struct.unpack_from("<I", data, 10)[0]
        w, h_raw = struct.unpack_from("<ii", data, 18)
        h = abs(h_raw)
        top_down = h_raw < 0
        row = ((w * 3 + 3) // 4) * 4
        pixels: list[tuple[int, int, int]] = []
        for y in range(h):
            by = y if top_down else (h - 1 - y)
            base = off + by * row
            for x in range(w):
                p = base + x * 3
                pixels.append((data[p + 2], data[p + 1], data[p]))
        return w, h, pixels

    if Image is None:
        raise RuntimeError("Pillow is required to read PNG files: pip install pillow")
    img = Image.open(path).convert("RGB")
    w, h = img.size
    getter = getattr(img, "get_flattened_data", img.getdata)
    return w, h, list(getter())


def rgb_to_hsv(r: int, g: int, b: int) -> tuple[int, int, int]:
    mx = max(r, g, b)
    mn = min(r, g, b)
    c = mx - mn
    s = 0 if mx == 0 else (c * 255 + mx // 2) // mx
    if c == 0:
        return 0, s, mx
    if mx == r:
        h = (60 * (g - b) / c) % 360.0
    elif mx == g:
        h = 60.0 * (b - r) / c + 120.0
    else:
        h = 60.0 * (r - g) / c + 240.0
    return int(round(h)) % 360, s, mx


def detect_target_2x2(
    w: int,
    h: int,
    pixels: list[tuple[int, int, int]],
    *,
    hue_min: int,
    hue_max: int,
    wrap: bool,
    min_sat: int,
    min_val: int,
    max_val: int,
    min_area_fullres: int,
    max_area_ratio: float,
    min_aspect: float,
    max_aspect: float,
    min_fill_ratio: float,
    roi_top_ratio: float,
    roi_bottom_ratio: float,
    top_clutter_max_area: float = 0.0,
) -> dict | None:
    cw, ch = w // 2, h // 2
    roi_y0 = min(ch, int(math.floor(ch * max(0.0, min(1.0, roi_top_ratio)))))
    roi_y1 = max(roi_y0, min(ch, int(math.ceil(ch * max(0.0, min(1.0, roi_bottom_ratio))))))
    if roi_y0 >= roi_y1:
        return None

    mask = [0] * (cw * ch)
    for cy in range(roi_y0, roi_y1):
        y0 = cy * 2
        y1 = min(h - 1, y0 + 1)
        row_off = cy * cw
        for cx in range(cw):
            x0 = cx * 2
            best_px = pixels[y0 * w + x0]
            best_y = 0.299 * best_px[0] + 0.587 * best_px[1] + 0.114 * best_px[2]
            for px in (
                pixels[y0 * w + x0 + 1],
                pixels[y1 * w + x0],
                pixels[y1 * w + x0 + 1],
            ):
                py = 0.299 * px[0] + 0.587 * px[1] + 0.114 * px[2]
                if py > best_y:
                    best_y = py
                    best_px = px
            hv, sv, vv = rgb_to_hsv(*best_px)
            in_h = (hv >= hue_min or hv <= hue_max) if wrap else (hue_min <= hv <= hue_max)
            if in_h and sv >= min_sat and min_val <= vv <= max_val:
                mask[row_off + cx] = 1

    vis = [0] * (cw * ch)
    full_pixels = float(w * h)
    scale_area = max(full_pixels / float(cw * ch), 1.0)
    min_grid_area = max(int(math.ceil(min_area_fullres / scale_area)), 1)
    top_clutter_y_max = int(round(h * 0.125))

    best = None
    for i in range(cw * ch):
        if not mask[i] or vis[i]:
            continue
        stack = [i]
        vis[i] = 1
        x0, y0, x1, y1, cnt = cw, ch, -1, -1, 0
        while stack:
            u = stack.pop()
            uy, ux = divmod(u, cw)
            cnt += 1
            if ux < x0:
                x0 = ux
            if uy < y0:
                y0 = uy
            if ux > x1:
                x1 = ux
            if uy > y1:
                y1 = uy
            if ux > 0 and mask[u - 1] and not vis[u - 1]:
                vis[u - 1] = 1
                stack.append(u - 1)
            if ux + 1 < cw and mask[u + 1] and not vis[u + 1]:
                vis[u + 1] = 1
                stack.append(u + 1)
            if uy > 0 and mask[u - cw] and not vis[u - cw]:
                vis[u - cw] = 1
                stack.append(u - cw)
            if uy + 1 < ch and mask[u + cw] and not vis[u + cw]:
                vis[u + cw] = 1
                stack.append(u + cw)

        if cnt < min_grid_area:
            continue
        bw = max(float(x1 - x0 + 1), 1.0)
        bh = max(float(y1 - y0 + 1), 1.0)
        area_ratio = (bw * 2.0) * (bh * 2.0) / full_pixels
        if area_ratio > max_area_ratio:
            continue
        blob_y = y0 * 2
        if top_clutter_max_area > 0.0 and blob_y < top_clutter_y_max and area_ratio < top_clutter_max_area:
            continue
        aspect = bw / bh
        if aspect < min_aspect or aspect > max_aspect:
            continue
        fill_ratio = cnt / (bw * bh)
        if fill_ratio < min_fill_ratio:
            continue
        score = area_ratio * (0.5 + fill_ratio)
        if best is None or score > best[0]:
            best = (
                score,
                {
                    "x": x0 * 2,
                    "y": blob_y,
                    "w": (x1 - x0 + 1) * 2,
                    "h": (y1 - y0 + 1) * 2,
                    "cx": (x0 + (x1 - x0 + 1) // 2) * 2,
                    "cy": (y0 + (y1 - y0 + 1) // 2) * 2,
                    "area_px": cnt * 4,
                    "area_ratio": round(area_ratio, 4),
                    "fill": round(fill_ratio, 2),
                    "asp": round(aspect, 2),
                },
            )
    return best[1] if best else None


def eval_config(cfg_path: Path, img_dir: Path) -> int:
    cfg = tomllib.loads(cfg_path.read_text(encoding="utf-8"))
    ball = cfg["ball"]
    bucket = cfg["bucket"]

    ball_kw = dict(
        hue_min=ball["hue_min"],
        hue_max=ball["hue_max"],
        wrap=False,
        min_sat=ball["min_sat"],
        min_val=ball["min_val"],
        max_val=ball.get("max_val", 255),
        min_area_fullres=ball["min_area_fullres"],
        max_area_ratio=ball["max_area_ratio"],
        min_aspect=ball["min_aspect"],
        max_aspect=ball["max_aspect"],
        min_fill_ratio=ball["min_fill_ratio"],
        roi_top_ratio=ball.get("roi_top_ratio", 0.0),
        roi_bottom_ratio=ball.get("roi_bottom_ratio", 1.0),
        top_clutter_max_area=0.08,  # matches TennisBallConfig::filter()
    )
    bucket_kw = dict(
        hue_min=bucket["hue_min"],
        hue_max=bucket["hue_max"],
        wrap=True,
        min_sat=bucket["min_sat"],
        min_val=bucket["min_val"],
        max_val=bucket.get("max_val", 255),
        min_area_fullres=bucket["min_area_fullres"],
        max_area_ratio=bucket["max_area_ratio"],
        min_aspect=bucket["min_aspect"],
        max_aspect=bucket["max_aspect"],
        min_fill_ratio=bucket["min_fill_ratio"],
        roi_top_ratio=bucket.get("roi_top_ratio", 0.05),
        roi_bottom_ratio=bucket.get("roi_bottom_ratio", 1.0),
        top_clutter_max_area=0.0,
    )

    frames = sorted(
        p
        for p in glob.glob(str(img_dir / "calib_*.*"))
        if p.lower().endswith((".png", ".bmp"))
    )
    if not frames:
        print(f"No calib_*.png/.bmp frames found in {img_dir}")
        return 1

    print(f"Config: {cfg_path}")
    print(f"  [ball]   H=[{ball['hue_min']},{ball['hue_max']}] S>={ball['min_sat']} V>={ball['min_val']} area>={ball['min_area_fullres']} fill>={ball['min_fill_ratio']}")
    print(f"  [bucket] H=[{bucket['hue_min']},{bucket['hue_max']}] S>={bucket['min_sat']} V>={bucket['min_val']} area>={bucket['min_area_fullres']} fill>={bucket['min_fill_ratio']}")
    print(f"Frames: {len(frames)} in {img_dir}\n")

    for fpath in frames:
        w, h, px = load_rgb(fpath)
        b_res = detect_target_2x2(w, h, px, **ball_kw)
        k_res = detect_target_2x2(w, h, px, **bucket_kw)
        name = os.path.basename(fpath)
        print(f"  {name:14s} | ball={b_res} | bucket={k_res}")
    return 0


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="Offline akars pure-color vision evaluator")
    parser.add_argument("--config", type=Path, default=repo_root / "akars.toml")
    parser.add_argument("--dir", type=Path, default=repo_root / "tools" / "calib_samples")
    args = parser.parse_args()
    return eval_config(args.config, args.dir)


if __name__ == "__main__":
    raise SystemExit(main())
