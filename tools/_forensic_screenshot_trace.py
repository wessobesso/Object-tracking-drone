#!/usr/bin/env python3
"""
Read-only forensic trace for the screenshot failure (cands=1, bloom=19).

Uses firmware-faithful HSV laserPixel (incl. laserRedCore) from detect_equiv_test.
Does not modify product code.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

import detect_equiv_test as eq

W, H, N = eq.W, eq.H, eq.N
BITS = eq.BITS
COLOR_LASER = eq.COLOR_LASER
COLOR_LASER_CHROMA = eq.COLOR_LASER_CHROMA


def rgb565(r: int, g: int, b: int) -> int:
    return ((r * 31 // 255) << 11) | ((g * 63 // 255) << 5) | (b * 31 // 255)


WHITE = 0xFFFF
# Screenshot lower bloom: JPEG Rmax~219 — red core, not white-clipped
RED_PEAK_220 = rgb565(220, 25, 25)
RED_PEAK_240 = rgb565(240, 30, 30)
GRAY = 0x8410


@dataclass
class Cfg:
    max_laser_area: int = 58
    min_laser_area: int = 10
    laser_min_density_pct: int = 28
    laser_tiny_core_min_area: int = 10
    laser_tiny_core_min_peak: int = 245
    laser_tiny_core_min_mean: int = 230
    laser_tiny_core_min_density_pct: int = 40
    laser_max_box_side: int = 24
    laser_centroid_softcap: int = 245
    laser_v_min: int = 235
    laser_s_max: int = 80


def appearance(area, peak, dens, chroma, bw, bh) -> float:
    if area <= 0:
        return -1.0
    dens_f = dens / 100.0
    chroma_frac = chroma / float(area)
    long_s, short_s = max(bw, bh), min(bw, bh)
    aspect_ex = (long_s / short_s - 1.0) if short_s else 0.0
    return (
        float(peak)
        * math.sqrt(float(area))
        * (0.40 + 0.60 * dens_f)
        * (1.0 + 2.0 * chroma_frac)
        / (1.0 + 0.35 * aspect_ex)
    )


def blank():
    return [GRAY] * N


def put_disk(frame, cx, cy, r, color):
    for y in range(cy - r, cy + r + 1):
        for x in range(cx - r, cx + r + 1):
            if 0 <= x < W and 0 <= y < H and (x - cx) ** 2 + (y - cy) ** 2 <= r * r:
                frame[y * W + x] = color


def grow_all(pixels, lut, cfg: Cfg):
    visited = bytearray(BITS)
    traces = []
    survivors = []
    cid = 0
    for seed in range(N):
        if eq.bit_get(visited, seed) or (lut[pixels[seed]] & COLOR_LASER) == 0:
            continue
        q = [seed]
        eq.bit_set(visited, seed)
        head = 0
        minx, miny, maxx, maxy = W, H, -1, -1
        sum_v = sum_w = sum_wx = sum_wy = 0
        chroma = 0
        peak_v = 0
        peak_x = peak_y = 0
        while head < len(q):
            idx = q[head]
            head += 1
            x, y = idx % W, idx // W
            vv = eq.rgb565_value(pixels[idx])
            sum_v += vv
            w = min(vv, cfg.laser_centroid_softcap)
            sum_w += w
            sum_wx += w * x
            sum_wy += w * y
            if vv >= peak_v:
                peak_v, peak_x, peak_y = vv, x, y
            if lut[pixels[idx]] & COLOR_LASER_CHROMA:
                chroma += 1
            minx, maxx = min(minx, x), max(maxx, x)
            miny, maxy = min(miny, y), max(maxy, y)
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = x + dx, y + dy
                    if not (0 <= nx < W and 0 <= ny < H):
                        continue
                    ni = ny * W + nx
                    if eq.bit_get(visited, ni):
                        continue
                    if (lut[pixels[ni]] & COLOR_LASER) == 0:
                        continue
                    eq.bit_set(visited, ni)
                    q.append(ni)

        area = len(q)
        bw, bh = maxx - minx + 1, maxy - miny + 1
        mean_u = sum_v // area
        dens = (area * 100) // (bw * bh) if bw * bh else 0
        aspect = float(max(bw, bh)) / float(min(bw, bh))
        cx = (sum_wx + sum_w // 2) // sum_w if sum_w else peak_x
        cy = (sum_wy + sum_w // 2) // sum_w if sum_w else peak_y
        score_raw = appearance(area, peak_v, dens, chroma, bw, bh)

        t = {
            "id": cid,
            "area": area,
            "box": (minx, miny, bw, bh),
            "cent": (cx, cy),
            "peak": peak_v,
            "mean": mean_u,
            "chroma": chroma,
            "dens": dens,
            "score_if_kept": score_raw,
            "reject": None,
            "path": None,
            "out_area": None,
        }
        cid += 1

        hot_peak = peak_v >= cfg.laser_tiny_core_min_peak
        if area < 2:
            t["reject"] = "AREA_MIN"; traces.append(t); continue
        if aspect > 3.5:
            t["reject"] = "ASPECT"; traces.append(t); continue
        force_clamp = False
        if area > cfg.max_laser_area:
            if not hot_peak:
                t["reject"] = (
                    f"AREA_MAX (area={area}>{cfg.max_laser_area}, "
                    f"peak={peak_v}<{cfg.laser_tiny_core_min_peak} → salvage blocked)"
                )
                traces.append(t)
                continue
            force_clamp = True
        if dens < cfg.laser_min_density_pct:
            t["reject"] = "DENSITY"; traces.append(t); continue
        if mean_u < (185 if area <= 8 else 200):
            t["reject"] = "MEAN"; traces.append(t); continue
        if peak_v < 210:
            t["reject"] = "PEAK"; traces.append(t); continue

        tiny = (
            cfg.laser_tiny_core_min_area <= 8
            and area >= cfg.laser_tiny_core_min_area
            and area <= 8
            and mean_u >= cfg.laser_tiny_core_min_mean
            and peak_v >= cfg.laser_tiny_core_min_peak
            and dens >= cfg.laser_tiny_core_min_density_pct
        )
        bright = (
            not tiny
            and peak_v >= cfg.laser_tiny_core_min_peak
            and mean_u >= 210
            and dens >= cfg.laser_min_density_pct
        )
        if tiny:
            t["path"] = "tiny_hot_core"
        elif bright:
            t["path"] = "bright_core"
            if chroma < 1 and not (force_clamp and peak_v >= 250):
                t["reject"] = "CHROMA"; traces.append(t); continue
        else:
            t["path"] = "chroma_rules"
            min_chroma = 1 if area <= 6 else 2
            if chroma < min_chroma or chroma * 100 < area * 2:
                t["reject"] = "CHROMA"; traces.append(t); continue

        out_area = area
        obw, obh = bw, bh
        if force_clamp or bw > cfg.laser_max_box_side or bh > cfg.laser_max_box_side:
            half = cfg.laser_max_box_side // 2
            cminx = max(minx, min(peak_x - half, maxx - cfg.laser_max_box_side + 1))
            cminy = max(miny, min(peak_y - half, maxy - cfg.laser_max_box_side + 1))
            cmaxx = min(maxx, cminx + cfg.laser_max_box_side - 1)
            cmaxy = min(maxy, cminy + cfg.laser_max_box_side - 1)
            obw = cmaxx - cminx + 1
            obh = cmaxy - cminy + 1
            out_area = min(out_area, obw * obh, cfg.max_laser_area)
            cx = min(max(cx, cminx), cmaxx)
            cy = min(max(cy, cminy), cmaxy)
        out_dens = (out_area * 100) // (obw * obh) if obw * obh else 0
        t["reject"] = "SURVIVED"
        t["out_area"] = out_area
        t["cent"] = (cx, cy)
        t["score_if_kept"] = appearance(out_area, peak_v, out_dens, chroma, obw, obh)
        traces.append(t)
        survivors.append(t)

    # post-merge min area (no multi-fragment merge in these scenes)
    kept = [s for s in survivors if s["out_area"] >= cfg.min_laser_area]
    rejected_min = [s for s in survivors if s["out_area"] < cfg.min_laser_area]
    return traces, survivors, kept, rejected_min


def run(title: str, frame: List[int]):
    cfg = Cfg()
    eq_cfg = eq.Config()
    eq_cfg.laser_v_min = cfg.laser_v_min
    eq_cfg.laser_s_max = cfg.laser_s_max
    lut = eq.build_color_lut(eq_cfg)

    # Mask CC count (raw COLOR_LASER) — what the UI laser mask shows
    visited = bytearray(BITS)
    mask_ccs = 0
    mask_areas = []
    for seed in range(N):
        if eq.bit_get(visited, seed) or (lut[frame[seed]] & COLOR_LASER) == 0:
            continue
        q = [seed]
        eq.bit_set(visited, seed)
        head = 0
        while head < len(q):
            idx = q[head]
            head += 1
            x, y = idx % W, idx // W
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = x + dx, y + dy
                    if not (0 <= nx < W and 0 <= ny < H):
                        continue
                    ni = ny * W + nx
                    if eq.bit_get(visited, ni):
                        continue
                    if (lut[frame[ni]] & COLOR_LASER) == 0:
                        continue
                    eq.bit_set(visited, ni)
                    q.append(ni)
        mask_ccs += 1
        mask_areas.append(len(q))

    print("=" * 72)
    print(title)
    print(f"MASK connected components: {mask_ccs} areas={sorted(mask_areas, reverse=True)}")
    print(
        f"thresholds: max_area={cfg.max_laser_area} min_area={cfg.min_laser_area} "
        f"salvage_peak>={cfg.laser_tiny_core_min_peak}"
    )

    traces, pre, kept, rejmin = grow_all(frame, lut, cfg)
    print("\nBEFORE merge — each mask CC through growth filters:")
    for t in traces:
        print(
            f"  id={t['id']} area={t['area']} box={t['box']} cent={t['cent']} "
            f"peak={t['peak']} mean={t['mean']} chroma={t['chroma']} dens={t['dens']}% "
            f"path={t['path']} => {t['reject']}"
            + (f" out_area={t['out_area']} score={t['score_if_kept']:.1f}" if t["out_area"] else "")
        )
    if rejmin:
        print(f"\nDropped by post-merge min_laser_area: {[r['out_area'] for r in rejmin]}")
    print(f"\nAFTER merge/min-area: cands={len(kept)}")
    for t in kept:
        print(
            f"  cand id={t['id']} area={t['out_area']} cent={t['cent']} "
            f"peak={t['peak']} score={t['score_if_kept']:.1f}"
        )
    if len(kept) == 1:
        c = kept[0]
        print(
            f"\n=> cands=1, bloom={c['out_area']}, selected cent={c['cent']}, "
            f"component id={c['id']}"
        )
        print(
            "=> Tracker select_laser_candidate: sole candidate wins "
            "(gates unused). Marker drawn at published laser_x/y = track center."
        )
    return kept


def main():
    # Peak V check for red synthetics
    for name, p in [("RED_220", RED_PEAK_220), ("RED_240", RED_PEAK_240), ("WHITE", WHITE)]:
        h, s, v = eq.rgb565_to_hsv(p)
        print(
            f"{name}: hsv=({h},{s},{v}) value={eq.rgb565_value(p)} "
            f"laserPixel={eq.laser_pixel(p, eq.Config())} "
            f"chroma={eq.laser_chromatic_support(p)} "
            f"hot_peak(>=245)={eq.rgb565_value(p) >= 245}"
        )

    # Scenario A: matches bloom=19 + large red mask blob rejected
    f = blank()
    # Upper white core ~19px near (102,83)
    put_disk(f, 102, 83, 2, WHITE)  # ~13
    for x, y in ((100, 81), (104, 85), (101, 84), (103, 82), (105, 83), (99, 83)):
        f[y * W + x] = WHITE
    # Lower large red bloom peak~220
    put_disk(f, 100, 110, 6, RED_PEAK_220)

    kept = run(
        "SCENARIO A (screenshot-faithful): upper white~19 @ (102,83); "
        "lower large RED peak~220",
        f,
    )

    # Scenario B: if lower were white-hot, salvage would keep it
    f2 = blank()
    put_disk(f2, 102, 83, 2, WHITE)
    for x, y in ((100, 81), (104, 85), (101, 84), (103, 82)):
        f2[y * W + x] = WHITE
    put_disk(f2, 100, 110, 6, WHITE)
    run("SCENARIO B (control): lower bloom WHITE-HOT peak=255 → salvage", f2)

    # Scenario C: pre-min_area world with tiny area=5 white + large red
    f3 = blank()
    put_disk(f3, 102, 83, 1, WHITE)
    put_disk(f3, 100, 110, 6, RED_PEAK_220)
    # temporarily show with min_area=4 old behavior note
    print("\n" + "=" * 72)
    print("NOTE: Original Nov-13 screenshot also fits AREA_MAX on large red/white>")
    print("max_laser_area without salvage (pre-salvage firmware), tiny-hot on upper.")
    print("Current telemetry bloom=19 implies the surviving cand area is 19 — not 5.")

    print("\n" + "=" * 72)
    print("MARKER COORDINATE PATH (verified in source, no code change)")
    print(
        "1) Component center (intensity centroid) in bestComponent\n"
        "2) select_laser_candidate() picks among result.lasers[] "
        "(here only 1 survives)\n"
        "3) update_laser_track()/laser_track_accept stores det + smooth x/y\n"
        "4) publish_laser_result → result.laser.center = round(track x/y)\n"
        "5) summary.laser_x/y = result.laser.center\n"
        "6) Browser: rect(laser_box, ..., laser_x, laser_y) cyan dot\n"
        "Conclusion: cyan marker IS at the selected component/track center.\n"
        "It is NOT mis-drawn relative to a hidden second candidate."
    )
    print(
        "\nRESPONSIBLE FUNCTION for cands=1:\n"
        "  custom_cv::bestComponent() laser growth filter in\n"
        "  main/green_detection_custom.h — branch:\n"
        "    if (area > cfg.max_laser_area) {\n"
        "      if (!hot_peak) fail(LASER_FAIL_AREA_MAX);\n"
        "    }\n"
        "  with hot_peak = (peak_v >= laser_tiny_core_min_peak) // 245\n"
        "The large lower mask CC never enters result.lasers[].\n"
        "NOT caused by: select_laser_candidate, update_laser_track, browser overlay,\n"
        "min_laser_area (19>=10), or fragment merge."
    )


if __name__ == "__main__":
    main()
