#!/usr/bin/env python3
"""Synthetic laser vs reflection / merge-size scenarios for sample-space detector."""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

W, H = 200, 148
N = W * H
BITS = (N + 7) // 8
COLOR_LASER = 2
COLOR_LASER_CHROMA = 4

# Near-white laser core + pink chroma (RGB565)
WHITE565 = 0xFFFF
PINK565 = 0xF810  # high R, some B — chromatic support
BLACK565 = 0x0000
GRAY565 = 0x8410


def rgb565(r: int, g: int, b: int) -> int:
    return ((r * 31 // 255) << 11) | ((g * 63 // 255) << 5) | (b * 31 // 255)


# Saturated red core: laserRedCore (mask-visible) but peak V ≈214 (<245)
RED_CORE_214 = rgb565(220, 25, 25)


@dataclass
class Config:
    laser_s_max: int = 80
    laser_v_min: int = 235
    max_laser_area: int = 58  # match firmware CIF→200×148 scale
    min_laser_area: int = 10  # post-merge floor (sample px); matches firmware
    laser_centroid_softcap: int = 245
    laser_min_density_pct: int = 28
    laser_tiny_core_min_area: int = 10  # aligned with min_laser_area
    laser_tiny_core_min_peak: int = 245
    laser_tiny_core_min_mean: int = 230
    laser_tiny_core_min_density_pct: int = 40
    laser_merge_link_px: int = 8
    laser_max_box_side: int = 24
    laser_max_merged_area: int = 116  # 2 * max_laser_area
    laser_dual_peak_sep_px: int = 6
    laser_dual_peak_min_v: int = 230


@dataclass
class Rect:
    x: int = 0
    y: int = 0
    width: int = 0
    height: int = 0


@dataclass
class Point:
    x: int = 0
    y: int = 0


@dataclass
class Detection:
    found: bool = False
    box: Rect = field(default_factory=Rect)
    center: Point = field(default_factory=Point)
    area: int = 0
    mean_value: int = 0
    mean_brightness: int = 0
    chroma_support: int = 0
    density_pct: int = 0
    reject_flags: int = 0


LASER_REJECT_MERGED_AREA = 1
LASER_REJECT_MERGED_BOX = 2
LASER_REJECT_MERGED_DENSITY = 4
LASER_REJECT_DUAL_PEAK = 8
LASER_REJECT_OVERSIZE = 16
LASER_FLAG_BOX_CLAMPED = 32


def rgb565_value(p: int) -> int:
    r = ((((p >> 11) & 31) * 255 + 15) // 31) & 0xFF
    g = ((((p >> 5) & 63) * 255 + 31) // 63) & 0xFF
    b = (((p & 31) * 255 + 15) // 31) & 0xFF
    return max(r, g, b)


def bit_get(buf: bytearray, i: int) -> bool:
    return (buf[i >> 3] & (1 << (i & 7))) != 0


def bit_set(buf: bytearray, i: int) -> None:
    buf[i >> 3] |= 1 << (i & 7)


def laser_appearance_score(d: Detection) -> float:
    if not d.found or d.area == 0:
        return -1.0
    peak = float(d.mean_value)
    area = float(d.area)
    dens = float(d.density_pct) / 100.0
    chroma_frac = float(d.chroma_support) / area
    bw, bh = d.box.width, d.box.height
    long_s = max(bw, bh)
    short_s = min(bw, bh)
    aspect_ex = (float(long_s) / float(short_s) - 1.0) if short_s > 0 else 0.0
    return (
        peak
        * math.sqrt(area)
        * (0.40 + 0.60 * dens)
        * (1.0 + 2.0 * chroma_frac)
        / (1.0 + 0.35 * aspect_ex)
    )


def put_disk(frame: List[int], cx: int, cy: int, r: int, p: int) -> None:
    for y in range(cy - r, cy + r + 1):
        for x in range(cx - r, cx + r + 1):
            if 0 <= x < W and 0 <= y < H and (x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r:
                frame[y * W + x] = p


def put_chroma_ring(frame: List[int], cx: int, cy: int, r: int) -> None:
    for y in range(cy - r - 1, cy + r + 2):
        for x in range(cx - r - 1, cx + r + 2):
            if not (0 <= x < W and 0 <= y < H):
                continue
            d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy)
            if r * r < d2 <= (r + 1) * (r + 1):
                frame[y * W + x] = PINK565


def rgb565_to_hsv(p: int) -> Tuple[int, int, int]:
    r = ((p >> 11) & 31) * (255.0 / 31.0)
    g = ((p >> 5) & 63) * (255.0 / 63.0)
    b = (p & 31) * (255.0 / 31.0)
    mx, mn = max(r, g, b), min(r, g, b)
    d = mx - mn
    h = 0.0
    if d > 0.0:
        if mx == r:
            h = 60.0 * (((g - b) / d) % 6.0)
        elif mx == g:
            h = 60.0 * (((b - r) / d) + 2.0)
        else:
            h = 60.0 * (((r - g) / d) + 4.0)
    if h < 0.0:
        h += 360.0
    return int(h * 0.5 + 0.5) & 0xFF, (
        0 if mx <= 0.0 else int(d * 255.0 / mx + 0.5) & 0xFF
    ), int(mx + 0.5) & 0xFF


def laser_red_core(h: int, s: int, v: int) -> bool:
    return (h <= 10 or h >= 150) and s >= 50 and v >= 190


def build_lut(cfg: Config) -> List[int]:
    """Firmware-faithful COLOR_LASER / COLOR_LASER_CHROMA (incl. laserRedCore)."""
    lut = [0] * 65536
    for p in range(65536):
        h, s, v = rgb565_to_hsv(p)
        flags = 0
        if (v >= cfg.laser_v_min and s <= cfg.laser_s_max) or laser_red_core(h, s, v):
            flags |= COLOR_LASER
        if laser_red_core(h, s, v) or (
            (h <= 10 or h >= 150) and s >= 45 and v >= 170
        ):
            flags |= COLOR_LASER_CHROMA
        lut[p] = flags
    return lut


def best_laser_components(
    pixels: List[int], lut: List[int], cfg: Config
) -> Tuple[List[Detection], Detection]:
    visited = bytearray(BITS)
    comps: List[Detection] = []
    best = Detection()
    best_score = -1.0
    for seed in range(N):
        if bit_get(visited, seed) or (lut[pixels[seed]] & COLOR_LASER) == 0:
            continue
        q = [seed]
        bit_set(visited, seed)
        head = 0
        minx, miny, maxx, maxy = W, H, -1, -1
        sum_v = sum_w = sum_wx = sum_wy = 0
        laser_support = 0
        peak_v = 0
        peak_x = peak_y = 0
        peak_sum_x = peak_sum_y = 0
        peak_n = 0
        while head < len(q):
            idx = q[head]
            head += 1
            x, y = idx % W, idx // W
            vv = rgb565_value(pixels[idx])
            sum_v += vv
            w = min(vv, cfg.laser_centroid_softcap) if cfg.laser_centroid_softcap else vv
            sum_w += w
            sum_wx += w * x
            sum_wy += w * y
            if vv > peak_v:
                peak_v = vv
                peak_sum_x, peak_sum_y, peak_n = x, y, 1
            elif vv == peak_v and peak_n > 0:
                peak_sum_x += x
                peak_sum_y += y
                peak_n += 1
            if lut[pixels[idx]] & COLOR_LASER_CHROMA:
                laser_support += 1
            minx, maxx = min(minx, x), max(maxx, x)
            miny, maxy = min(miny, y), max(maxy, y)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = x + dx, y + dy
                    if nx < 0 or ny < 0 or nx >= W or ny >= H:
                        continue
                    ni = ny * W + nx
                    if bit_get(visited, ni):
                        continue
                    if (lut[pixels[ni]] & COLOR_LASER) == 0:
                        continue
                    bit_set(visited, ni)
                    q.append(ni)
        if peak_n > 0:
            peak_x = (peak_sum_x + peak_n // 2) // peak_n
            peak_y = (peak_sum_y + peak_n // 2) // peak_n
        area = len(q)
        bw, bh = maxx - minx + 1, maxy - miny + 1
        if area < 2 or bw <= 0 or bh <= 0:
            continue
        aspect = float(max(bw, bh)) / float(min(bw, bh))
        mean_u = sum_v // area
        box_area = bw * bh
        density_pct = (area * 100) // box_area if box_area else 0
        hot_peak = peak_v >= cfg.laser_tiny_core_min_peak
        if aspect > 3.5:
            continue
        if density_pct < cfg.laser_min_density_pct:
            continue
        if mean_u < (185 if area <= 8 else 200) or peak_v < 210:
            continue
        # Match firmware: hot-peak OR chroma-dense salvage for oversized CCs.
        chroma_dense_salvage = (
            density_pct >= 50
            and laser_support * 100 >= area * 50
            and mean_u >= 200
            and peak_v >= 210
        )
        force_core_clamp = False
        if area > cfg.max_laser_area:
            if hot_peak or chroma_dense_salvage:
                force_core_clamp = True
            else:
                continue
        tiny = (
            cfg.laser_tiny_core_min_area <= 8
            and area >= cfg.laser_tiny_core_min_area
            and area <= 8
            and mean_u >= cfg.laser_tiny_core_min_mean
            and peak_v >= cfg.laser_tiny_core_min_peak
            and density_pct >= cfg.laser_tiny_core_min_density_pct
        )
        bright_core = (
            not tiny
            and peak_v >= cfg.laser_tiny_core_min_peak
            and mean_u >= 210
            and density_pct >= cfg.laser_min_density_pct
        )
        if tiny:
            pass
        elif bright_core:
            if laser_support < 1 and not (force_core_clamp and peak_v >= 250):
                continue
        else:
            min_chroma = 1 if area <= 6 else 2
            if laser_support < min_chroma or laser_support * 100 < area * 2:
                continue
        cx = (sum_wx + sum_w // 2) // sum_w if sum_w else peak_x
        cy = (sum_wy + sum_w // 2) // sum_w if sum_w else peak_y
        reject_flags = 0
        out_minx, out_miny, out_bw, out_bh, out_area = minx, miny, bw, bh, area
        oversized = area > cfg.max_laser_area
        if oversized or bw > cfg.laser_max_box_side or bh > cfg.laser_max_box_side:
            # Chroma-dense salvage anchors on centroid; hot-peak on peak.
            anchor_centroid = oversized and peak_v < cfg.laser_tiny_core_min_peak
            ax = cx if anchor_centroid else peak_x
            ay = cy if anchor_centroid else peak_y
            half = cfg.laser_max_box_side // 2
            cminx, cminy = ax - half, ay - half
            cmaxx = cminx + cfg.laser_max_box_side - 1
            cmaxy = cminy + cfg.laser_max_box_side - 1
            cminx = max(minx, min(cminx, maxx - cfg.laser_max_box_side + 1))
            cminy = max(miny, min(cminy, maxy - cfg.laser_max_box_side + 1))
            cmaxx = min(maxx, cminx + cfg.laser_max_box_side - 1)
            cmaxy = min(maxy, cminy + cfg.laser_max_box_side - 1)
            out_minx, out_miny = cminx, cminy
            out_bw, out_bh = cmaxx - cminx + 1, cmaxy - cminy + 1
            cap = out_bw * out_bh
            out_area = min(out_area, cap, cfg.max_laser_area)
            # Keep intensity centroid; only clamp it into the box.
            cx = min(max(cx, cminx), cmaxx)
            cy = min(max(cy, cminy), cmaxy)
            reject_flags |= LASER_FLAG_BOX_CLAMPED
        out_density = (out_area * 100) // (out_bw * out_bh) if out_bw * out_bh else 0
        if oversized and (reject_flags & LASER_FLAG_BOX_CLAMPED):
            pre_dens = (area * 100) // (bw * bh) if bw * bh else 0
            if out_density < pre_dens:
                out_density = pre_dens
        cand = Detection(
            True,
            Rect(out_minx, out_miny, out_bw, out_bh),
            Point(cx, cy),
            out_area,
            peak_v,
            mean_u,
            laser_support,
            out_density,
            reject_flags,
        )
        comps.append(cand)
        sc = laser_appearance_score(cand)
        if sc > best_score:
            best_score = sc
            best = cand
    comps.sort(key=lambda d: -d.area)
    return comps[:8], best


def fragments_touch(a: Detection, b: Detection, link: int) -> bool:
    ax2, ay2 = a.box.x + a.box.width, a.box.y + a.box.height
    bx2, by2 = b.box.x + b.box.width, b.box.y + b.box.height
    gap_x = bx2 <= a.box.x and a.box.x - bx2 or (ax2 <= b.box.x and b.box.x - ax2 or 0)
    gap_y = by2 <= a.box.y and a.box.y - by2 or (ay2 <= b.box.y and b.box.y - ay2 or 0)
    # rewrite clearly
    if ax2 <= b.box.x:
        gap_x = b.box.x - ax2
    elif bx2 <= a.box.x:
        gap_x = a.box.x - bx2
    else:
        gap_x = 0
    if ay2 <= b.box.y:
        gap_y = b.box.y - ay2
    elif by2 <= a.box.y:
        gap_y = a.box.y - by2
    else:
        gap_y = 0
    return gap_x <= link and gap_y <= link


def unite_laser(a: Detection, b: Detection) -> Detection:
    x1 = min(a.box.x, b.box.x)
    y1 = min(a.box.y, b.box.y)
    x2 = max(a.box.x + a.box.width, b.box.x + b.box.width)
    y2 = max(a.box.y + a.box.height, b.box.y + b.box.height)
    bw, bh = x2 - x1, y2 - y1
    area = a.area + b.area
    hot = a if a.mean_value >= b.mean_value else b
    mean_sum = a.mean_brightness * a.area + b.mean_brightness * b.area
    dens = (area * 100) // (bw * bh) if bw * bh else 0
    return Detection(
        True,
        Rect(x1, y1, bw, bh),
        Point(hot.center.x, hot.center.y),
        area,
        hot.mean_value,
        mean_sum // area if area else 0,
        a.chroma_support + b.chroma_support,
        dens,
        a.reject_flags | b.reject_flags,
    )


def merged_valid(u: Detection, cfg: Config) -> Tuple[bool, int]:
    rej = 0
    if u.area > cfg.laser_max_merged_area:
        rej |= LASER_REJECT_MERGED_AREA
    if u.box.width > cfg.laser_max_box_side or u.box.height > cfg.laser_max_box_side:
        rej |= LASER_REJECT_MERGED_BOX
    if u.density_pct < cfg.laser_min_density_pct:
        rej |= LASER_REJECT_MERGED_DENSITY
    return rej == 0, rej


def merge_laser(comps: List[Detection], cfg: Config) -> Tuple[List[Detection], Detection, int]:
    lasers = list(comps)
    reject_flags = 0
    link = cfg.laser_merge_link_px
    dual_sep = cfg.laser_dual_peak_sep_px
    dual_v = cfg.laser_dual_peak_min_v
    merged = True
    while merged:
        merged = False
        for i in range(len(lasers)):
            for j in range(i + 1, len(lasers)):
                if not fragments_touch(lasers[i], lasers[j], link):
                    continue
                dx = lasers[i].center.x - lasers[j].center.x
                dy = lasers[i].center.y - lasers[j].center.y
                if (
                    dx * dx + dy * dy >= dual_sep * dual_sep
                    and lasers[i].mean_value >= dual_v
                    and lasers[j].mean_value >= dual_v
                ):
                    reject_flags |= LASER_REJECT_DUAL_PEAK
                    continue
                u = unite_laser(lasers[i], lasers[j])
                ok, rej = merged_valid(u, cfg)
                if not ok:
                    reject_flags |= rej
                    continue
                lasers[i] = u
                del lasers[j]
                merged = True
                break
            if merged:
                break
    kept: List[Detection] = []
    min_area = cfg.min_laser_area if cfg.min_laser_area else 10
    for d in lasers:
        if d.area < min_area:
            continue
        ok, rej = merged_valid(d, cfg)
        if not ok:
            reject_flags |= rej | LASER_REJECT_OVERSIZE
            continue
        kept.append(d)
    if not kept:
        return [], Detection(), reject_flags
    best = max(kept, key=laser_appearance_score)
    return kept, best, reject_flags


def run_frame(frame: List[int], cfg: Config) -> Tuple[Detection, List[Detection], int]:
    lut = build_lut(cfg)
    comps, _ = best_laser_components(frame, lut, cfg)
    kept, best, rej = merge_laser(comps, cfg)
    return best, kept, rej


def blank() -> List[int]:
    return [GRAY565] * N


def assert_true(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def test_smaller_reflection() -> None:
    # Real laser larger with chroma; tiny hotter pinprick reflection nearby.
    f = blank()
    put_disk(f, 100, 80, 3, WHITE565)
    put_chroma_ring(f, 100, 80, 3)
    put_disk(f, 112, 80, 1, WHITE565)  # smaller reflection (~5px)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "expected laser")
    assert_true(abs(best.center.x - 100) <= 3, f"picked reflection? center={best.center}")
    assert_true(best.area >= Config().min_laser_area, f"expected larger core area, got {best.area}")
    assert_true(all(abs(c.center.x - 100) <= 3 for c in cands),
                f"pinprick reflection survived: {[(c.area, c.center) for c in cands]}")


def test_screenshot_reflection_above_laser() -> None:
    """Regression: screenshot case — small upper reflection, large lower laser.

    Firmware previously rejected the lower bloom (area > max_laser_area≈58)
    while the tiny reflection passed tiny-hot-core → cands=1 on the wrong spot.
    """
    f = blank()
    # Upper reflection near sample (102, 83)
    put_disk(f, 102, 83, 1, WHITE565)
    # Lower actual laser near (100, 105): disk r=5 → area~78 > 58, with chroma ring
    put_disk(f, 100, 105, 5, WHITE565)
    put_chroma_ring(f, 100, 105, 5)
    best, cands, rej = run_frame(f, Config())
    assert_true(best.found, "expected laser detection")
    assert_true(
        len(cands) >= 1,
        f"expected surviving candidate(s), got {len(cands)} reject={rej:#x}",
    )
    # Min-area floor drops the ~5px upper reflection before tracking.
    assert_true(
        all(c.center.y >= 95 for c in cands),
        f"upper reflection survived: {[(c.area, c.center) for c in cands]}",
    )
    assert_true(
        best.center.y >= 95,
        f"upper reflection won: center={best.center} (want lower laser ~y=105)",
    )
    assert_true(
        abs(best.center.x - 100) <= 6,
        f"wrong x: center={best.center}",
    )


def test_brighter_reflection() -> None:
    f = blank()
    put_disk(f, 90, 70, 3, WHITE565)
    put_chroma_ring(f, 90, 70, 3)
    # Smaller but fully clipped reflection
    put_disk(f, 104, 70, 1, WHITE565)
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "expected laser")
    assert_true(abs(best.center.x - 90) <= 4, f"brighter reflection stole lock: {best.center}")


def test_touching() -> None:
    f = blank()
    put_disk(f, 100, 80, 3, WHITE565)
    put_chroma_ring(f, 100, 80, 3)
    put_disk(f, 107, 80, 2, WHITE565)
    put_chroma_ring(f, 107, 80, 2)
    best, cands, rej = run_frame(f, Config())
    assert_true(best.found, "expected detection")
    # Either kept separate (dual peak) or merged with valid size
    assert_true(
        best.box.width <= 24 and best.box.height <= 24,
        f"bbox too large: {best.box.width}x{best.box.height}",
    )


def test_partial_overlap() -> None:
    f = blank()
    put_disk(f, 100, 80, 3, WHITE565)
    put_chroma_ring(f, 100, 80, 3)
    put_disk(f, 104, 80, 3, WHITE565)
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "expected detection")
    assert_true(best.box.width <= 24 and best.box.height <= 24, "oversized after overlap")


def test_complete_overlap() -> None:
    f = blank()
    put_disk(f, 100, 80, 3, WHITE565)
    put_chroma_ring(f, 100, 80, 3)
    put_disk(f, 100, 80, 2, WHITE565)
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "indistinguishable overlap should still detect one spot")
    assert_true(abs(best.center.x - 100) <= 2 and abs(best.center.y - 80) <= 2, "center ok")


def test_legitimate_halo() -> None:
    f = blank()
    put_disk(f, 100, 80, 5, WHITE565)
    put_chroma_ring(f, 100, 80, 5)
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "legitimate halo must remain detectable")
    # May be clamped to max_laser_area when salvaged from oversized bloom.
    assert_true(best.area >= 20, f"halo area too small: {best.area}")
    assert_true(best.area <= 58, f"salvaged area should cap at max: {best.area}")


def test_unrelated_reflections() -> None:
    f = blank()
    put_disk(f, 100, 80, 3, WHITE565)
    put_chroma_ring(f, 100, 80, 3)
    put_disk(f, 40, 40, 1, WHITE565)
    put_disk(f, 160, 120, 1, WHITE565)
    put_disk(f, 30, 120, 1, WHITE565)
    best, cands, rej = run_frame(f, Config())
    assert_true(best.found, "expected real laser")
    assert_true(abs(best.center.x - 100) <= 3, f"unrelated glint selected: {best.center}")
    assert_true(len(cands) == 1 and cands[0].area >= Config().min_laser_area,
                f"glints must be area-rejected: {[(c.area, c.center) for c in cands]}")
    assert_true(best.box.width <= 24, "merged unrelated reflections into huge box")


def test_chain_merge_blocked() -> None:
    # Chain of bright spots that old kLink=12 + transitive merge would unite.
    f = blank()
    for i, x in enumerate(range(40, 160, 10)):
        put_disk(f, x, 80, 2 if i == 6 else 1, WHITE565)
        if i == 6:
            put_chroma_ring(f, x, 80, 2)
    best, cands, rej = run_frame(f, Config())
    if best.found:
        assert_true(
            best.box.width <= 24,
            f"chain merge produced huge bbox w={best.box.width} reject={rej:#x}",
        )


def test_overlapping_spots_one_component() -> None:
    f = blank()
    put_disk(f, 100, 100, 4, WHITE565)
    put_chroma_ring(f, 100, 100, 4)
    put_disk(f, 103, 102, 3, WHITE565)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "expected overlapping detection")
    assert_true(abs(best.center.x - 101) <= 5 and abs(best.center.y - 101) <= 5,
                f"center not in combined core: {best.center}")
    assert_true(best.area >= 8, f"collapsed to tiny frag: area={best.area}")


def test_large_blob_tiny_hot_pixel() -> None:
    """Large bright region with one corner pinprick must keep a core center."""
    f = blank()
    put_disk(f, 100, 100, 5, WHITE565)
    put_chroma_ring(f, 100, 100, 5)
    # Extra saturated corner pixel (same white — plateau + edge seed)
    f[(100 + 5) * W + (100 + 5)] = WHITE565
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "expected laser")
    assert_true(abs(best.center.x - 100) <= 4 and abs(best.center.y - 100) <= 4,
                f"edge hot pixel stole center: {best.center}")
    assert_true(best.area >= 20, f"area collapsed: {best.area}")


def test_flat_plateau_not_edge_centered() -> None:
    f = blank()
    put_disk(f, 100, 90, 4, WHITE565)
    put_chroma_ring(f, 100, 90, 4)
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "expected laser")
    # Intensity centroid / plateau average should sit near disk center, not rim.
    assert_true(abs(best.center.x - 100) <= 2 and abs(best.center.y - 90) <= 2,
                f"plateau edge lock: {best.center}")


def test_one_two_pixel_spec_rejected() -> None:
    f = blank()
    f[80 * W + 100] = WHITE565
    f[80 * W + 101] = WHITE565
    best, cands, _ = run_frame(f, Config())
    assert_true(not best.found and len(cands) == 0,
                f"1–2px spec must not be a candidate: best={best.found} cands={len(cands)}")


def test_small_reflection_near_prev_rejected() -> None:
    """Screenshot-like: area≈5 reflection must die; larger laser farther away wins."""
    f = blank()
    put_disk(f, 102, 83, 1, WHITE565)  # ~5px reflection (prior lock locus)
    put_disk(f, 100, 105, 5, WHITE565)
    put_chroma_ring(f, 100, 105, 5)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "expected real laser")
    assert_true(all(c.center.y >= 95 for c in cands),
                f"reflection survived min-area: {[(c.area, c.center) for c in cands]}")
    assert_true(best.center.y >= 95 and best.area >= Config().min_laser_area,
                f"wrong pick: {best.center} area={best.area}")
    assert_true(all(c.area >= Config().min_laser_area for c in cands),
                "sub-minimum candidate leaked")


def test_classified_core_smaller_than_visible_bloom() -> None:
    """Large visible wash; only the hot classified core must remain valid."""
    f = blank()
    # Dim brown/gray surround (not laserRedCore) around a hot white core.
    for y in range(90, 120):
        for x in range(85, 115):
            if (x - 100) ** 2 + (y - 105) ** 2 <= 14 ** 2:
                f[y * W + x] = rgb565(90, 70, 50)
    put_disk(f, 100, 105, 3, WHITE565)
    put_chroma_ring(f, 100, 105, 3)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "classified core must detect")
    assert_true(best.area >= Config().min_laser_area, f"core too small: {best.area}")
    assert_true(best.area < 80, f"visible wash should not inflate area: {best.area}")
    assert_true(abs(best.center.x - 100) <= 4 and abs(best.center.y - 105) <= 4,
                f"center drift: {best.center}")


def test_chroma_dense_oversized_red_salvage() -> None:
    """Screenshot failure: area~113, dens~66%, peak~214, strong red chroma."""
    f = blank()
    put_disk(f, 100, 110, 6, RED_CORE_214)  # ~113 px
    lut = build_lut(Config())
    pre, _ = best_laser_components(f, lut, Config())
    assert_true(len(pre) == 1, f"expected one salvaged cand, got {len(pre)}")
    d = pre[0]
    assert_true(d.area <= Config().max_laser_area, f"uncapped area {d.area}")
    assert_true(d.area >= Config().min_laser_area, f"salvage too small {d.area}")
    assert_true(d.reject_flags & LASER_FLAG_BOX_CLAMPED, "expected core clamp")
    assert_true(abs(d.center.x - 100) <= 3 and abs(d.center.y - 110) <= 3,
                f"centroid drift: {d.center}")
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found and best.area == d.area, "salvaged laser must publish")


def test_reflection19_loses_to_chroma_dense_laser() -> None:
    """Area-19 reflection must not beat salvaged ~113 red laser."""
    f = blank()
    # Upper reflection ~19px (white + pink)
    put_disk(f, 102, 83, 2, WHITE565)
    for x, y in ((99, 83), (105, 83), (102, 80), (102, 86), (100, 81), (104, 85)):
        f[y * W + x] = PINK565
    # Lower actual laser
    put_disk(f, 100, 110, 6, RED_CORE_214)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "expected laser")
    assert_true(best.center.y >= 100, f"reflection won: {best.center} area={best.area}")
    assert_true(best.area >= 40, f"expected salvaged core, got area={best.area}")
    # Reflection may still be a cand, but must lose appearance selection.
    lower = [c for c in cands if c.center.y >= 100]
    assert_true(len(lower) >= 1, f"salvaged laser missing: {[(c.area, c.center) for c in cands]}")


def test_diffuse_weak_chroma_oversized_rejected() -> None:
    """Large sparse weakly chromatic red wash must not salvage."""
    f = blank()
    # Sparse red speckles over a large bbox → low density, weak support fraction.
    for y in range(70, 130, 3):
        for x in range(70, 140, 3):
            f[y * W + x] = RED_CORE_214
    best, cands, _ = run_frame(f, Config())
    assert_true(not best.found and len(cands) == 0,
                f"diffuse wash must reject: cands={[(c.area, c.density_pct) for c in cands]}")


def test_white_hot_oversized_salvage_still_works() -> None:
    f = blank()
    put_disk(f, 100, 100, 6, WHITE565)
    put_chroma_ring(f, 100, 100, 6)
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "white-hot oversized must salvage")
    assert_true(best.area <= Config().max_laser_area, f"area {best.area}")
    assert_true(best.reject_flags & LASER_FLAG_BOX_CLAMPED, "expected clamp")
    assert_true(abs(best.center.x - 100) <= 4 and abs(best.center.y - 100) <= 4,
                f"center {best.center}")


def test_tiny_sat_pixel_not_center_in_red_bloom() -> None:
    """Tiny saturated corner inside large red CC must not own the center."""
    f = blank()
    put_disk(f, 100, 110, 6, RED_CORE_214)
    f[(110 - 6) * W + (100 - 6)] = WHITE565  # corner hot pixel
    best, _, _ = run_frame(f, Config())
    assert_true(best.found, "expected salvaged laser")
    assert_true(abs(best.center.x - 100) <= 4 and abs(best.center.y - 110) <= 4,
                f"corner sat stole center: {best.center}")


def test_fragments_valid_after_merge() -> None:
    """Two sub-minimum fringe pieces combine past min_laser_area."""
    f = blank()
    for x, y in ((100, 80), (101, 80), (102, 80), (100, 81), (101, 81)):
        f[y * W + x] = WHITE565
    f[80 * W + 99] = PINK565
    for x, y in ((104, 80), (105, 80), (106, 80), (104, 81), (105, 81)):
        f[y * W + x] = WHITE565
    f[80 * W + 107] = PINK565
    lut = build_lut(Config())
    pre, _ = best_laser_components(f, lut, Config())
    assert_true(len(pre) >= 2, f"expected split fringe, got {len(pre)}")
    assert_true(all(c.area < Config().min_laser_area for c in pre),
                f"pre-merge pieces should be under floor: {[c.area for c in pre]}")
    best, cands, _ = run_frame(f, Config())
    assert_true(best.found, "merged fringe must become a candidate")
    assert_true(best.area >= Config().min_laser_area, f"merged area {best.area}")
    assert_true(len(cands) == 1, f"expected one merged cand, got {len(cands)}")


def main() -> int:
    tests = [
        ("smaller_reflection", test_smaller_reflection),
        ("brighter_reflection", test_brighter_reflection),
        ("screenshot_reflection_above_laser", test_screenshot_reflection_above_laser),
        ("touching", test_touching),
        ("partial_overlap", test_partial_overlap),
        ("complete_overlap", test_complete_overlap),
        ("legitimate_halo", test_legitimate_halo),
        ("unrelated_reflections", test_unrelated_reflections),
        ("chain_merge_blocked", test_chain_merge_blocked),
        ("overlapping_spots_one_component", test_overlapping_spots_one_component),
        ("large_blob_tiny_hot_pixel", test_large_blob_tiny_hot_pixel),
        ("flat_plateau_not_edge_centered", test_flat_plateau_not_edge_centered),
        ("one_two_pixel_spec_rejected", test_one_two_pixel_spec_rejected),
        ("small_reflection_near_prev_rejected", test_small_reflection_near_prev_rejected),
        ("classified_core_smaller_than_visible_bloom", test_classified_core_smaller_than_visible_bloom),
        ("fragments_valid_after_merge", test_fragments_valid_after_merge),
        ("chroma_dense_oversized_red_salvage", test_chroma_dense_oversized_red_salvage),
        ("reflection19_loses_to_chroma_dense_laser", test_reflection19_loses_to_chroma_dense_laser),
        ("diffuse_weak_chroma_oversized_rejected", test_diffuse_weak_chroma_oversized_rejected),
        ("white_hot_oversized_salvage_still_works", test_white_hot_oversized_salvage_still_works),
        ("tiny_sat_pixel_not_center_in_red_bloom", test_tiny_sat_pixel_not_center_in_red_bloom),
    ]
    fails = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:
            print(f"FAIL {name}: {e}")
            fails += 1
    if fails:
        print(f"{fails} laser reflection tests failed")
        return 1
    print(f"All {len(tests)} laser reflection tests passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
